import cv2
import numpy as np
import glob
import yaml

# 체커보드 내부 코너 수 (실제 사각형 수 - 1)
CHESSBOARD_SIZE = (8, 6)
SQUARE_SIZE_MM = 39.0  # 한 칸의 실제 크기 (mm), 자로 잰 값

# 화면 가장자리 위치가 틀어질 때만 True로 바꾼다 (광각 렌즈용 왜곡 모델)
USE_RATIONAL_MODEL = False

SUBPIX_CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
MIN_PAIRS = 15

# 3D 좌표 생성
objp = np.zeros((CHESSBOARD_SIZE[0] * CHESSBOARD_SIZE[1], 3), np.float32)
objp[:, :2] = np.mgrid[0:CHESSBOARD_SIZE[0], 0:CHESSBOARD_SIZE[1]].T.reshape(-1, 2)
objp *= SQUARE_SIZE_MM / 1000.0  # mm → m

objpoints = []
imgpoints_l = []
imgpoints_r = []
names = []

left_images = sorted(glob.glob("calibration/left/*.png"))
right_images = sorted(glob.glob("calibration/right/*.png"))

for fl, fr in zip(left_images, right_images):
    img_l = cv2.imread(fl)
    img_r = cv2.imread(fr)
    gray_l = cv2.cvtColor(img_l, cv2.COLOR_BGR2GRAY)
    gray_r = cv2.cvtColor(img_r, cv2.COLOR_BGR2GRAY)

    ret_l, corners_l = cv2.findChessboardCorners(gray_l, CHESSBOARD_SIZE)
    ret_r, corners_r = cv2.findChessboardCorners(gray_r, CHESSBOARD_SIZE)

    if ret_l and ret_r:
        # 코너 정밀화
        corners_l = cv2.cornerSubPix(gray_l, corners_l, (5, 5), (-1, -1), SUBPIX_CRITERIA)
        corners_r = cv2.cornerSubPix(gray_r, corners_r, (5, 5), (-1, -1), SUBPIX_CRITERIA)
        objpoints.append(objp)
        imgpoints_l.append(corners_l)
        imgpoints_r.append(corners_r)
        names.append(fl)
        print(f"OK: {fl}")
    else:
        print(f"SKIP: {fl}")

print(f"\n사용한 쌍: {len(names)} / {len(left_images)}")
if len(names) < MIN_PAIRS:
    raise SystemExit(f"쌍이 {MIN_PAIRS}개보다 적습니다. 더 찍으세요.")

model_flag = cv2.CALIB_RATIONAL_MODEL if USE_RATIONAL_MODEL else 0
image_size = gray_l.shape[::-1]

# 개별 카메라 캘리브레이션
rms_l, K1, D1, _, _ = cv2.calibrateCamera(
    objpoints, imgpoints_l, image_size, None, None, flags=model_flag
)
rms_r, K2, D2, _, _ = cv2.calibrateCamera(
    objpoints, imgpoints_r, image_size, None, None, flags=model_flag
)

# 스테레오 캘리브레이션
flags = cv2.CALIB_FIX_INTRINSIC | model_flag
ret, K1, D1, K2, D2, R, T, _, _ = cv2.stereoCalibrate(
    objpoints, imgpoints_l, imgpoints_r,
    K1, D1, K2, D2,
    image_size, flags=flags
)

# 투영 행렬 P1, P2 생성
P1 = np.hstack((K1, np.zeros((3, 1))))
P2 = K2 @ np.hstack((R, T))

# 저장
calib_data = {
    "K1": K1.tolist(),
    "D1": D1.tolist(),
    "K2": K2.tolist(),
    "D2": D2.tolist(),
    "R": R.tolist(),
    "T": T.tolist(),
    "P1": P1.tolist(),
    "P2": P2.tolist(),
    "image_size": list(image_size),
}

with open("calibration/stereo_params.yaml", "w") as f:
    yaml.dump(calib_data, f)

hfov_l = 2 * np.degrees(np.arctan(image_size[0] / (2 * K1[0, 0])))
hfov_r = 2 * np.degrees(np.arctan(image_size[0] / (2 * K2[0, 0])))

print(f"\n캘리브레이션 완료. 재투영 오차: {ret:.4f} pixels")
print("0.5 pixel 이하면 양호, 1.0 이상이면 다시 촬영 권장")
print(f"카메라별 오차 L/R: {rms_l:.4f} / {rms_r:.4f} pixels")
print(f"이미지 크기: {calib_data['image_size']}")
print(f"두 카메라 간격: {np.linalg.norm(T) * 1000:.1f} mm (줄자 값과 비교)")
print(f"가로 시야각 L/R: {hfov_l:.1f} / {hfov_r:.1f} 도")

# 오차가 큰 쌍 찾기
errors = []
for name, obj, pts_l, pts_r in zip(names, objpoints, imgpoints_l, imgpoints_r):
    # 평평한 보드는 자세가 두 가지로 풀릴 수 있어, 오른쪽과 더 잘 맞는 쪽을 쓴다
    _, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj, pts_l, K1, D1, flags=cv2.SOLVEPNP_IPPE)
    pair_errors = []
    for rvec, tvec in zip(rvecs, tvecs):
        R_right = R @ cv2.Rodrigues(rvec)[0]
        t_right = R @ tvec + T
        projected, _ = cv2.projectPoints(obj, cv2.Rodrigues(R_right)[0], t_right, K2, D2)
        diff = projected.reshape(-1, 2) - pts_r.reshape(-1, 2)
        pair_errors.append(float(np.sqrt(np.mean(np.sum(diff**2, axis=1)))))
    errors.append((min(pair_errors), name))

print("\n오차가 큰 쌍 (1.5 pixel을 넘으면 left, right에서 같은 번호를 지우고 다시 실행)")
for error, name in sorted(errors, reverse=True)[:5]:
    print(f"{name}: {error:.2f} px")