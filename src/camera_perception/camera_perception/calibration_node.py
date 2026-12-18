import cv2
import csv
import glob
import os
import numpy as np
from pathlib import Path

# IRCV 실습 자료 기준 체커보드 설정
CHECKERBOARD = (10, 7)
SQUARE_SIZE = 0.025  # meter

BASE = Path.home() / 'camera_ws'
IMAGE_DIR = BASE / 'calibration_images'
OUTPUT_DIR = BASE / 'calibration_output'

CORNER_DIR = OUTPUT_DIR / 'corners'
UNDISTORT_DIR = OUTPUT_DIR / 'undistorted'

CORNER_DIR.mkdir(parents=True, exist_ok=True)
UNDISTORT_DIR.mkdir(parents=True, exist_ok=True)

# 체커보드의 실제 좌표
objp = np.zeros(
    (CHECKERBOARD[0] * CHECKERBOARD[1], 3),
    dtype=np.float32
)

objp[:, :2] = np.mgrid[
    0:CHECKERBOARD[0],
    0:CHECKERBOARD[1]
].T.reshape(-1, 2)

objp *= SQUARE_SIZE

objpoints = []
imgpoints = []
valid_images = []

# PNG, JPG, JPEG 지원
images = []
for ext in ('*.png', '*.jpg', '*.jpeg'):
    images.extend(glob.glob(str(IMAGE_DIR / ext)))
images = sorted(images)

print('Images found:', len(images))

image_size = None

criteria = (
    cv2.TERM_CRITERIA_EPS +
    cv2.TERM_CRITERIA_MAX_ITER,
    30,
    0.001
)

# 1. 체커보드 코너 검출
for filename in images:
    frame = cv2.imread(filename)

    if frame is None:
        print('Cannot read:', filename)
        continue

    gray = cv2.cvtColor(
        frame, cv2.COLOR_BGR2GRAY
    )

    current_size = gray.shape[::-1]

    if image_size is None:
        image_size = current_size

    if current_size != image_size:
        print('Image size mismatch:', filename)
        continue

    found, corners = cv2.findChessboardCorners(
        gray, CHECKERBOARD, None
    )

    if not found:
        print('Corners not found:', filename)
        continue

    corners = cv2.cornerSubPix(
        gray, corners, (11, 11), (-1, -1),
        criteria
    )

    objpoints.append(objp.copy())
    imgpoints.append(corners)
    valid_images.append(filename)

    display = frame.copy()

    cv2.drawChessboardCorners(
        display, CHECKERBOARD,
        corners, found
    )

    cv2.imwrite(
        str(CORNER_DIR / Path(filename).name),
        display
    )

    print('Corners detected:', filename)

# 2. 유효 이미지 개수 확인
if len(valid_images) < 10:
    print()
    print('Not enough valid calibration images.')
    print('At least 10 different board views are required.')
    print('No calibration result was saved.')
    raise SystemExit(1)

# 3. 카메라 내부 파라미터 추정
rms, K, D, rvecs, tvecs = cv2.calibrateCamera(
    objpoints,
    imgpoints,
    image_size,
    None,
    None
)

print('\n===== Calibration Results =====')
print('Valid images:', len(valid_images))
print('Image size:', image_size)
print('Calibration RMS (px):', rms)
print('\nCamera Matrix K:\n', K)
print('\nDistortion Coefficients D:\n', D)

# 4. 이미지별 재투영 오차 계산
report = []
all_squared_errors = []

for i, filename in enumerate(valid_images):
    projected, _ = cv2.projectPoints(
        objpoints[i],
        rvecs[i],
        tvecs[i],
        K,
        D
    )

    observed = imgpoints[i].reshape(-1, 2)
    predicted = projected.reshape(-1, 2)

    errors = np.linalg.norm(
        observed - predicted,
        axis=1
    )

    image_rmse = float(
        np.sqrt(np.mean(errors ** 2))
    )

    all_squared_errors.extend(
        (errors ** 2).tolist()
    )

    report.append({
        'filename': Path(filename).name,
        'reprojection_rmse_px': image_rmse,
        'num_corners': len(errors)
    })

# 전체 코너 기준 RMSE
overall_rmse = float(
    np.sqrt(np.mean(all_squared_errors))
)

# 5. CSV 보고서 저장
csv_path = OUTPUT_DIR / 'calibration_report.csv'

with open(csv_path, 'w', newline='') as f:
    writer = csv.DictWriter(
        f,
        fieldnames=[
            'filename',
            'reprojection_rmse_px',
            'num_corners'
        ]
    )

    writer.writeheader()
    writer.writerows(report)

# 6. 왜곡 보정 이미지 저장
for filename in valid_images:
    frame = cv2.imread(filename)

    undistorted = cv2.undistort(
        frame, K, D
    )

    cv2.imwrite(
        str(UNDISTORT_DIR / Path(filename).name),
        undistorted
    )

# 7. 최종 보정값 저장
np.savez(
    str(OUTPUT_DIR / 'calibration_result.npz'),
    K=K,
    D=D,
    rms=rms,
    reprojection_rmse=overall_rmse,
    image_width=image_size[0],
    image_height=image_size[1],
    square_size=SQUARE_SIZE
)

print('\n===== Final Report =====')
print('OpenCV calibration RMS:', rms)
print('Reprojection RMSE (px):', overall_rmse)
print('Valid images:', len(valid_images))
print('Results saved to:', OUTPUT_DIR)
print('Calibration completed!')
