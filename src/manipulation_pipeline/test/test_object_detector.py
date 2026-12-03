from types import SimpleNamespace

import numpy as np
import pytest

from manipulation_pipeline.object_detector import image_to_array


def _msg(array, encoding, pad=0):
    """Fake sensor_msgs/Image, optionally with row padding in `step`."""
    data = np.ascontiguousarray(array)
    row = data.reshape(data.shape[0], -1).view(np.uint8)
    padded = np.pad(row, ((0, 0), (0, pad)))
    return SimpleNamespace(height=array.shape[0], width=array.shape[1],
                           encoding=encoding, step=padded.shape[1],
                           data=padded.tobytes())


def test_bgr8_round_trip_with_row_padding():
    bgr = np.random.default_rng(0).integers(0, 255, (4, 5, 3), dtype=np.uint8)
    assert np.array_equal(image_to_array(_msg(bgr, 'bgr8', pad=3)), bgr)


def test_rgb8_is_converted_to_bgr():
    rgb = np.zeros((2, 2, 3), dtype=np.uint8)
    rgb[..., 0] = 200  # red channel first
    assert np.all(image_to_array(_msg(rgb, 'rgb8'))[..., 2] == 200)


def test_32fc1_depth_in_metres():
    depth = np.array([[0.5, 0.76], [np.nan, 1.0]], dtype=np.float32)
    out = image_to_array(_msg(depth, '32FC1', pad=8))
    assert np.array_equal(out, depth, equal_nan=True)


def test_16uc1_depth_is_converted_from_millimetres():
    depth_mm = np.array([[760, 0]], dtype=np.uint16)
    assert image_to_array(_msg(depth_mm, '16UC1')) == pytest.approx(np.array([[0.76, 0.0]]))


def test_unsupported_encoding_raises():
    with pytest.raises(ValueError):
        image_to_array(_msg(np.zeros((1, 1), dtype=np.uint8), 'mono8'))
