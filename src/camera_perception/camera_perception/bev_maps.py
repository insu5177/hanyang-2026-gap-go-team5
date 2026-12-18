"""Cached geometry for a single raw-color-to-corner-BEV resampling."""
import cv2
import numpy as np

from .corner_lane import SIZE, WIDE_SIZE, _WIDE_HOMOGRAPHY


def corner_rectification_maps(intrinsic, distortion, rotation, projection):
    """Compose rectification and BEV projection, retaining the rectified ROI."""
    map_x, map_y = cv2.initUndistortRectifyMap(
        intrinsic, distortion, rotation, _WIDE_HOMOGRAPHY @ projection,
        WIDE_SIZE, cv2.CV_32FC1,
    )
    y, x = np.indices(WIDE_SIZE[::-1], dtype=np.float32)
    points = np.stack((x, y), axis=-1).reshape(-1, 1, 2)
    rectified = cv2.perspectiveTransform(points, np.linalg.inv(_WIDE_HOMOGRAPHY))
    rectified = rectified.reshape(*WIDE_SIZE[::-1], 2)
    valid = ((rectified[:, :, 0] >= 0) & (rectified[:, :, 0] <= SIZE[0] - 1)
             & (rectified[:, :, 1] >= 0) & (rectified[:, :, 1] <= SIZE[1] - 1))
    map_x[~valid] = -1
    map_y[~valid] = -1
    return cv2.convertMaps(map_x, map_y, cv2.CV_16SC2)
