"""
Colour-based object detection and RGB-D deprojection.

Pure NumPy/OpenCV code with no ROS dependency, so it can be unit-tested
without a running ROS graph. The ROS nodes only convert messages and call
into this module.
"""

from dataclasses import dataclass
import math

import cv2
import numpy as np


# Red wraps around hue 0 in OpenCV's 0-179 hue range, so it needs two bands.
RED_HSV_RANGES = (
    ((0, 120, 70), (10, 255, 255)),
    ((170, 120, 70), (179, 255, 255)),
)

# Pixels within this distance of the closest object pixel count as the top
# face. Anything further away is a side face seen at an angle.
TOP_FACE_DEPTH_BAND = 0.004


@dataclass(frozen=True)
class CameraIntrinsics:
    """Pinhole camera model (no distortion)."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    @classmethod
    def from_fov(cls, width, height, hfov_deg):
        """Build square-pixel intrinsics from a horizontal field of view."""
        fx = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
        return cls(fx, fx, (width - 1) / 2.0, (height - 1) / 2.0, width, height)

    @classmethod
    def from_k(cls, k, width, height):
        """Build intrinsics from a row-major 3x3 K matrix (CameraInfo.k)."""
        return cls(k[0], k[4], k[2], k[5], width, height)

    def as_k(self):
        """Return the row-major 3x3 K matrix as a flat list."""
        return [self.fx, 0.0, self.cx, 0.0, self.fy, self.cy, 0.0, 0.0, 1.0]


@dataclass(frozen=True, eq=False)
class Detection:
    """A segmented object blob in the image."""

    u: float            # centroid column (px)
    v: float            # centroid row (px)
    area: float         # contour area (px^2)
    bbox: tuple         # (x, y, w, h)
    mask: np.ndarray    # uint8 mask of the blob, 255 inside


def segment_colour(bgr, hsv_ranges=RED_HSV_RANGES):
    """Return a binary mask of pixels inside any of the HSV ranges."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = np.zeros(bgr.shape[:2], dtype=np.uint8)
    for low, high in hsv_ranges:
        mask |= cv2.inRange(hsv, np.array(low), np.array(high))
    # Opening removes isolated noise pixels before contour extraction.
    kernel = np.ones((3, 3), np.uint8)
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)


def detect_largest_blob(bgr, hsv_ranges=RED_HSV_RANGES, min_area=50.0):
    """Find the largest colour blob; return a Detection or None."""
    mask = segment_colour(bgr, hsv_ranges)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(contour)
    if area < min_area:
        return None
    moments = cv2.moments(contour)
    blob = np.zeros_like(mask)
    cv2.drawContours(blob, [contour], -1, 255, thickness=cv2.FILLED)
    return Detection(
        u=moments['m10'] / moments['m00'],
        v=moments['m01'] / moments['m00'],
        area=area,
        bbox=cv2.boundingRect(contour),
        mask=blob,
    )


def deproject(u, v, depth, intrinsics):
    """Back-project pixel (u, v) at a given depth into the optical frame."""
    x = (u - intrinsics.cx) * depth / intrinsics.fx
    y = (v - intrinsics.cy) * depth / intrinsics.fy
    return np.array([x, y, depth])


def project(point, intrinsics):
    """Project an optical-frame point to pixel coordinates (u, v)."""
    x, y, z = point
    return (intrinsics.fx * x / z + intrinsics.cx,
            intrinsics.fy * y / z + intrinsics.cy)


def top_face_pixels(depth, mask, band=TOP_FACE_DEPTH_BAND):
    """
    Select the object pixels that belong to its top face.

    Returns (rows, cols, depths) of valid pixels within `band` metres of the
    nearest object surface, or None when the blob has no valid depth. The
    5th percentile is used as "nearest" so single noisy pixels don't shift it.
    """
    rows, cols = np.nonzero(mask)
    depths = depth[rows, cols]
    valid = np.isfinite(depths) & (depths > 0.0)
    if not np.any(valid):
        return None
    rows, cols, depths = rows[valid], cols[valid], depths[valid]
    near = depths <= np.percentile(depths, 5) + band
    return rows[near], cols[near], depths[near]


def estimate_object_centre(bgr, depth, intrinsics, object_height,
                           hsv_ranges=RED_HSV_RANGES, min_area=50.0):
    """
    Estimate the 3D centre of a box-shaped object seen from above.

    The camera sees the top face, so the centroid of the top-face pixels is
    deprojected at their median depth, then moved half the object height
    down. This assumes a top-down camera (optical axis vertical).

    Returns (centre_xyz_in_optical_frame, detection), or (None, detection)
    when the object is not found or has no valid depth.
    """
    detection = detect_largest_blob(bgr, hsv_ranges, min_area)
    if detection is None:
        return None, None
    top = top_face_pixels(depth, detection.mask)
    if top is None:
        return None, detection
    rows, cols, depths = top
    top_depth = float(np.median(depths))
    u, v = float(cols.mean()), float(rows.mean())
    top_point = deproject(u, v, top_depth, intrinsics)
    # The centre lies straight below the top face. With a vertical optical
    # axis "straight below" is +z in the optical frame. (Moving along the
    # viewing ray instead would add a lateral error for off-centre objects.)
    centre = top_point + np.array([0.0, 0.0, object_height / 2.0])
    return centre, detection


# ---------- synthetic RGB-D rendering ----------

# Camera optical frame looking straight down: optical x = world x,
# optical y = -world y, optical z = -world z (180 deg about world x).
TOP_DOWN_QUATERNION = (1.0, 0.0, 0.0, 0.0)  # (x, y, z, w)


def optical_to_world_top_down(point, camera_xyz):
    """Transform an optical-frame point of a top-down camera into the world."""
    x, y, z = point
    cx, cy, cz = camera_xyz
    return np.array([cx + x, cy - y, cz - z])


def render_top_down_box(intrinsics, camera_xyz, box_centre, box_size,
                        table_z=0.0, box_bgr=(30, 30, 200),
                        table_bgr=(110, 110, 110), noise_std=0.0, rng=None):
    """
    Ray-cast an RGB-D image of an axis-aligned box on a table.

    The camera looks straight down from `camera_xyz`. Returns (bgr uint8,
    depth float32 in metres). Side faces are shaded darker than the top, and
    optional Gaussian depth noise imitates a real depth sensor.
    """
    w, h = intrinsics.width, intrinsics.height
    us, vs = np.meshgrid(np.arange(w), np.arange(h))
    # Ray direction per unit optical depth, expressed in world axes.
    dx = (us - intrinsics.cx) / intrinsics.fx
    dy = -(vs - intrinsics.cy) / intrinsics.fy
    dz = -np.ones_like(dx)
    origin = np.asarray(camera_xyz, dtype=float)
    half = np.asarray(box_size, dtype=float) / 2.0
    lo = np.asarray(box_centre, dtype=float) - half
    hi = np.asarray(box_centre, dtype=float) + half

    t_near = np.full(dx.shape, -np.inf)
    t_far = np.full(dx.shape, np.inf)
    entry_axis = np.zeros(dx.shape, dtype=int)
    for axis, d in enumerate((dx, dy, dz)):
        with np.errstate(divide='ignore', invalid='ignore'):
            t1 = (lo[axis] - origin[axis]) / d
            t2 = (hi[axis] - origin[axis]) / d
        parallel = d == 0
        inside = (origin[axis] >= lo[axis]) & (origin[axis] <= hi[axis])
        t_min = np.where(parallel, np.where(inside, -np.inf, np.inf), np.minimum(t1, t2))
        t_max = np.where(parallel, np.where(inside, np.inf, -np.inf), np.maximum(t1, t2))
        entry_axis = np.where(t_min > t_near, axis, entry_axis)
        t_near = np.maximum(t_near, t_min)
        t_far = np.minimum(t_far, t_max)
    hit_box = (t_near <= t_far) & (t_far > 0)

    table_depth = origin[2] - table_z
    depth = np.where(hit_box, t_near, table_depth).astype(np.float32)

    bgr = np.empty((h, w, 3), dtype=np.uint8)
    bgr[:] = table_bgr
    side = np.clip(np.array(box_bgr) * 0.6, 0, 255).astype(np.uint8)
    bgr[hit_box & (entry_axis == 2)] = box_bgr
    bgr[hit_box & (entry_axis != 2)] = side

    if noise_std > 0.0:
        rng = rng or np.random.default_rng()
        depth = depth + rng.normal(0.0, noise_std, depth.shape).astype(np.float32)
    return bgr, depth
