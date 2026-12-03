import numpy as np
import pytest

from manipulation_pipeline.vision import (
    CameraIntrinsics,
    deproject,
    detect_largest_blob,
    estimate_object_centre,
    optical_to_world_top_down,
    project,
    render_top_down_box,
    top_face_pixels,
)

INTR = CameraIntrinsics.from_fov(640, 480, 60.0)
CAMERA = (0.55, 0.0, 0.80)
CUBE = 0.04


def _estimate_world(box_centre, noise_std=0.0, seed=0):
    bgr, depth = render_top_down_box(
        INTR, CAMERA, box_centre, (CUBE,) * 3, noise_std=noise_std,
        rng=np.random.default_rng(seed))
    centre, detection = estimate_object_centre(bgr, depth, INTR, CUBE)
    assert centre is not None and detection is not None
    return optical_to_world_top_down(centre, CAMERA)


# ---------- camera model ----------

def test_intrinsics_from_fov_and_k_round_trip():
    assert INTR.fx == pytest.approx(320.0 / np.tan(np.radians(30.0)))
    assert INTR.cx == pytest.approx(319.5)
    again = CameraIntrinsics.from_k(INTR.as_k(), 640, 480)
    assert again == INTR


def test_project_deproject_round_trip():
    point = np.array([0.07, -0.03, 0.75])
    u, v = project(point, INTR)
    assert deproject(u, v, point[2], INTR) == pytest.approx(point)


# ---------- detection ----------

def test_detects_red_blob_at_projected_position():
    bgr, _ = render_top_down_box(INTR, CAMERA, (0.6, 0.05, 0.02), (CUBE,) * 3)
    detection = detect_largest_blob(bgr)
    # Top-face centre of the cube, in the optical frame.
    expected = project(np.array([0.05, -0.05, 0.80 - 0.04]), INTR)
    assert detection.u == pytest.approx(expected[0], abs=2.0)
    assert detection.v == pytest.approx(expected[1], abs=2.0)


def test_no_detection_without_red_object():
    grey = np.full((480, 640, 3), 110, dtype=np.uint8)
    assert detect_largest_blob(grey) is None
    centre, detection = estimate_object_centre(grey, np.ones((480, 640)), INTR, CUBE)
    assert centre is None and detection is None


def test_small_blobs_below_min_area_are_ignored():
    bgr = np.full((480, 640, 3), 110, dtype=np.uint8)
    bgr[100:105, 100:105] = (30, 30, 200)  # 5x5 px speck
    assert detect_largest_blob(bgr, min_area=50.0) is None


def test_largest_of_several_blobs_is_chosen():
    bgr = np.full((480, 640, 3), 110, dtype=np.uint8)
    bgr[50:60, 50:60] = (30, 30, 200)
    bgr[200:260, 300:360] = (30, 30, 200)
    detection = detect_largest_blob(bgr)
    assert detection.u == pytest.approx(329.5, abs=1.0)
    assert detection.v == pytest.approx(229.5, abs=1.0)


# ---------- depth handling ----------

def test_top_face_excludes_side_faces():
    # Far off-centre, so a side face of the cube is visible to the camera.
    bgr, depth = render_top_down_box(INTR, CAMERA, (0.75, 0.15, 0.02), (CUBE,) * 3)
    detection = detect_largest_blob(bgr)
    _, _, depths = top_face_pixels(depth, detection.mask)
    assert depths.max() == pytest.approx(0.76, abs=0.005)
    assert np.count_nonzero(detection.mask) > len(depths)  # sides were dropped


def test_invalid_depth_pixels_are_ignored():
    bgr, depth = render_top_down_box(INTR, CAMERA, (0.6, 0.05, 0.02), (CUBE,) * 3)
    detection = detect_largest_blob(bgr)
    holes = depth.copy()
    rows, cols = np.nonzero(detection.mask)
    holes[rows[::2], cols[::2]] = np.nan
    holes[rows[1::4], cols[1::4]] = 0.0
    centre, _ = estimate_object_centre(bgr, holes, INTR, CUBE)
    world = optical_to_world_top_down(centre, CAMERA)
    assert world == pytest.approx([0.6, 0.05, 0.02], abs=0.003)


def test_no_valid_depth_returns_detection_only():
    bgr, depth = render_top_down_box(INTR, CAMERA, (0.6, 0.05, 0.02), (CUBE,) * 3)
    centre, detection = estimate_object_centre(bgr, np.zeros_like(depth), INTR, CUBE)
    assert centre is None and detection is not None


# ---------- end-to-end position accuracy ----------

@pytest.mark.parametrize('box_centre', [
    (0.60, 0.05, 0.02),
    (0.45, -0.10, 0.02),
    (0.70, 0.12, 0.02),
    (0.55, 0.00, 0.05),
])
def test_estimated_centre_matches_ground_truth(box_centre):
    assert _estimate_world(box_centre) == pytest.approx(box_centre, abs=0.003)


def test_estimate_is_robust_to_depth_noise():
    truth = np.array([0.6, 0.05, 0.02])
    errors = [
        np.linalg.norm(_estimate_world(truth, noise_std=0.002, seed=s) - truth)
        for s in range(5)
    ]
    assert max(errors) < 0.005
