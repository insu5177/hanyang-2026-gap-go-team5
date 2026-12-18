"""Verify composed BEV maps retain geometry and the rectified image bounds."""
import cv2
import numpy as np

from camera_perception.bev_maps import corner_rectification_maps
from camera_perception.corner_lane import SIZE, WIDE_SIZE, _WIDE_HOMOGRAPHY


def test_fused_map_matches_inverse_geometry_and_masks_outside_rectified_roi():
    projection = np.array([[400., 0., 480.], [0., 400., 300.], [0., 0., 1.]])
    intrinsic = projection.copy()
    intrinsic[:2] *= 2
    maps = corner_rectification_maps(intrinsic, np.zeros(5), np.eye(3), projection)
    map_x, map_y = cv2.convertMaps(*maps, cv2.CV_32FC1)
    yy, xx = np.indices(WIDE_SIZE[::-1], dtype=np.float32)
    coords = np.stack((xx, yy), axis=-1).reshape(-1, 1, 2)
    rectified = cv2.perspectiveTransform(coords, np.linalg.inv(_WIDE_HOMOGRAPHY))
    rectified = rectified.reshape(*WIDE_SIZE[::-1], 2)
    valid = ((rectified[:, :, 0] >= 0) & (rectified[:, :, 0] <= SIZE[0] - 1)
             & (rectified[:, :, 1] >= 0) & (rectified[:, :, 1] <= SIZE[1] - 1))
    np.testing.assert_allclose(map_x[valid], rectified[:, :, 0][valid] * 2, atol=.032, rtol=0)
    np.testing.assert_allclose(map_y[valid], rectified[:, :, 1][valid] * 2, atol=.032, rtol=0)
    assert np.all(map_x[~valid] == -1)
    assert np.all(map_y[~valid] == -1)
