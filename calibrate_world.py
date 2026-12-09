"""책상 기준 월드 캘리브레이션 (초안).

렌즈 값(K, D)은 stereo_params.yaml 값을 그대로 쓰고, 책상 위에 눕힌 체커보드를
두 카메라로 동시에 찍어 P1, P2를 새로 만든다. 이후 삼각측량 결과는 다음 좌표계가 된다.

    원점: 보드의 첫 번째 코너 (책상 면)
    x: 던지는 방향 / y: 왼쪽 / z: 위쪽 (단위 m, 00_DATA_PROTOCOL.md 4-1절)

사용법 (백엔드 폴더에서 실행, config.py를 함께 사용):
    python calibrate_world.py --square-mm 25 --cols 8 --rows 6

    --square-mm : 자로 잰 한 칸 크기 (mm)
    --cols/--rows : 내부 코너 수 (실제 칸 수 - 1)

키: SPACE 촬영 / f 원점을 반대쪽 코너로 / s 저장 / r 다시 찍기 / ESC 종료
"""

import argparse

import cv2
import numpy as np
import yaml
import ctypes

AVERAGE_FRAMES = 15  # 코너 잡음을 줄이기 위해 평균 낼 프레임 수
CORNER_FLAGS = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
SUBPIX_CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
GOOD_TRIANGULATION_MM = 3.0
BASELINE_WARN_MM = 10.0


def board_points(cols, rows, square_m):
    """z가 위를 향하도록 y를 음수 방향으로 둔다 (x × y = 위쪽)."""
    points = np.zeros((cols * rows, 3), np.float64)
    points[:, 0] = np.tile(np.arange(cols), rows) * square_m
    points[:, 1] = -np.repeat(np.arange(rows), cols) * square_m
    return points


def solve_camera(obj, corners, K, D):
    ok, rvec, tvec = cv2.solvePnP(obj, corners, K, D)
    if not ok:
        raise RuntimeError("solvePnP 실패")
    R, _ = cv2.Rodrigues(rvec)
    projected, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    reproj = float(np.sqrt(np.mean(np.sum((projected - corners) ** 2, axis=2))))
    return {
        "R": R,
        "t": tvec,
        "P": K @ np.hstack((R, tvec)),
        "center": (-R.T @ tvec).ravel(),
        "reproj_px": reproj,
    }


def triangulate(P1, P2, K1, D1, K2, D2, corners_l, corners_r):
    pts_l = cv2.undistortPoints(corners_l, K1, D1, P=K1).reshape(-1, 2).T
    pts_r = cv2.undistortPoints(corners_r, K2, D2, P=K2).reshape(-1, 2).T
    point_4d = cv2.triangulatePoints(P1, P2, pts_l, pts_r)
    return (point_4d[:3] / point_4d[3]).T


def solve_world(obj, corners_l, corners_r, K1, D1, K2, D2, stored_baseline_m):
    """두 카메라의 코너 순서가 180도 어긋날 수 있다. 뒤집힌 순서도 복원 오차는 똑같이 작으므로,
    오른쪽 카메라 위치가 저장된 카메라 간격과 맞는 순서를 고른다."""
    left = solve_camera(obj, corners_l, K1, D1)
    candidates = [(c, solve_camera(obj, c, K2, D2)) for c in (corners_r, corners_r[::-1])]
    corners_r, right = min(
        candidates,
        key=lambda item: abs(
            np.linalg.norm(left["center"] - item[1]["center"]) - stored_baseline_m
        ),
    )
    if left["center"][2] <= 0 or right["center"][2] <= 0:
        raise RuntimeError("카메라가 책상 아래로 계산됨: 코너 순서 또는 보드 설정을 확인하세요")
    world = triangulate(left["P"], right["P"], K1, D1, K2, D2, corners_l, corners_r)
    error_m = np.linalg.norm(world - obj, axis=1)
    return {
        "left": left,
        "right": right,
        "corners_r": corners_r,
        "rms_mm": float(np.sqrt(np.mean(error_m**2)) * 1000),
        "max_mm": float(error_m.max() * 1000),
    }


def align_order(reference, corners):
    """프레임마다 코너 순서가 뒤집혀도 평균이 망가지지 않게 기준 프레임에 맞춘다."""
    same = np.linalg.norm(reference - corners)
    flipped = np.linalg.norm(reference - corners[::-1])
    return corners if same <= flipped else corners[::-1]


def find_corners(frame, size):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCorners(gray, size, CORNER_FLAGS)
    if not found:
        return None
    # 비스듬히 보면 칸이 납작해지므로, 정밀화 창이 옆 코너를 넘지 않게 간격에 맞춘다
    # 책상에 눕힌 보드는 세로(행 사이) 간격이 특히 좁아지므로 가로·세로 이웃을 모두 본다
    grid = corners.reshape(size[1], size[0], 2)
    spacing = min(
        np.linalg.norm(np.diff(grid, axis=1), axis=2).min(),
        np.linalg.norm(np.diff(grid, axis=0), axis=2).min(),
    )
    half = int(np.clip(spacing * 0.4, 2, 11))
    return cv2.cornerSubPix(gray, corners, (half, half), (-1, -1), SUBPIX_CRITERIA)



def print_report(result, stored_baseline_m):
    left, right = result["left"], result["right"]
    baseline_m = float(np.linalg.norm(left["center"] - right["center"]))
    print("\n--- 결과 ---")
    print(f"재투영 오차 L/R : {left['reproj_px']:.3f} / {right['reproj_px']:.3f} px (0.5 이하 권장)")
    print(f"보드 코너 복원 오차 : RMS {result['rms_mm']:.2f} mm, 최대 {result['max_mm']:.2f} mm")
    print(f"왼쪽 카메라 위치(m) : {np.round(left['center'], 3)}")
    print(f"오른쪽 카메라 위치(m): {np.round(right['center'], 3)}")
    print(f"두 카메라 간격 : {baseline_m * 1000:.1f} mm (기존 값 {stored_baseline_m * 1000:.1f} mm)")
    print("→ 카메라 위치의 z(책상 위 높이)를 줄자로 잰 값과 비교하세요")
    if abs(baseline_m - stored_baseline_m) * 1000 > BASELINE_WARN_MM:
        print("[경고] 간격 차이가 큽니다. 카메라가 움직였거나 --square-mm 값이 틀렸을 수 있습니다")
    if result["rms_mm"] > GOOD_TRIANGULATION_MM:
        print("[경고] 복원 오차가 큽니다. 보드가 평평한지, 양쪽 렌즈 값이 맞는지 확인하세요")


def draw_axes(frame, camera, K, D, length_m, origin_text):
    rvec, _ = cv2.Rodrigues(camera["R"])
    cv2.drawFrameAxes(frame, K, D, rvec, camera["t"], length_m, 3)
    cv2.putText(frame, origin_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)


def configure_camera(cap, config):
    """런타임(VisionProcessor)과 같은 설정으로 찍어야 렌즈 값과 맞는다."""
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*config.CAM_FOURCC))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, config.CAM_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.CAM_HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, config.CAM_FPS)
    cap.set(cv2.CAP_PROP_AUTOFOCUS, config.CAM_AUTOFOCUS)
    cap.set(cv2.CAP_PROP_FOCUS, config.CAM_FOCUS)
    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, config.CAM_AUTO_EXPOSURE)
    cap.set(cv2.CAP_PROP_EXPOSURE, config.CAM_EXPOSURE)


def read_pair(cap_l, cap_r):
    cap_l.grab()
    cap_r.grab()
    ok_l, frame_l = cap_l.retrieve()
    ok_r, frame_r = cap_r.retrieve()
    return (frame_l, frame_r) if ok_l and ok_r else None


def capture_corners(cap_l, cap_r, size):
    ref_l, ref_r, sum_l, sum_r, count = None, None, None, None, 0
    for _ in range(AVERAGE_FRAMES * 3):
        pair = read_pair(cap_l, cap_r)
        if pair is None:
            continue
        corners_l, corners_r = find_corners(pair[0], size), find_corners(pair[1], size)
        if corners_l is None or corners_r is None:
            continue
        if ref_l is None:
            ref_l, ref_r = corners_l, corners_r
            sum_l, sum_r = np.zeros_like(ref_l, np.float64), np.zeros_like(ref_r, np.float64)
        sum_l += align_order(ref_l, corners_l)
        sum_r += align_order(ref_r, corners_r)
        count += 1
        if count == AVERAGE_FRAMES:
            break
    if count == 0:
        return None
    return sum_l / count, sum_r / count


def main():
    import config  # 백엔드 폴더의 config.py

    parser = argparse.ArgumentParser()
    parser.add_argument("--square-mm", type=float, required=True, help="자로 잰 한 칸 크기")
    parser.add_argument("--cols", type=int, default=8, help="가로 내부 코너 수")
    parser.add_argument("--rows", type=int, default=6, help="세로 내부 코너 수")
    parser.add_argument("--input", default="calibration/stereo_params.yaml")
    parser.add_argument("--output", default="calibration/stereo_world.yaml")
    args = parser.parse_args()

    with open(args.input) as f:
        calib = yaml.safe_load(f)
    K1, D1 = np.array(calib["K1"]), np.array(calib["D1"])
    K2, D2 = np.array(calib["K2"]), np.array(calib["D2"])
    stored_baseline_m = float(np.linalg.norm(calib["T"]))

    if list(calib["image_size"]) != [config.CAM_WIDTH, config.CAM_HEIGHT]:
        raise SystemExit(
            f"렌즈 값 해상도 {calib['image_size']}와 실행 해상도 "
            f"{[config.CAM_WIDTH, config.CAM_HEIGHT]}가 다릅니다. "
            "같은 설정으로 렌즈 캘리브레이션을 다시 하세요."
        )

    size = (args.cols, args.rows)
    square_m = args.square_mm / 1000.0
    obj = board_points(args.cols, args.rows, square_m)

    cap_l = cv2.VideoCapture(config.CAM_LEFT_ID, cv2.CAP_DSHOW)
    cap_r = cv2.VideoCapture(config.CAM_RIGHT_ID, cv2.CAP_DSHOW)
    configure_camera(cap_l, config)
    configure_camera(cap_r, config)

    result, corners = None, None
    print("SPACE: 촬영 / f: 원점 뒤집기 / s: 저장 / r: 다시 찍기 / ESC: 종료")
    while True:
        pair = read_pair(cap_l, cap_r)
        if pair is None:
            continue
        frame_l, frame_r = pair
        if result is not None:
            axis_m = square_m * 3
            draw_axes(frame_l, result["left"], K1, D1, axis_m, "x:red y:green z:blue  (s=save)")
            draw_axes(frame_r, result["right"], K2, D2, axis_m, "x:red y:green z:blue")
        
        # 모니터 해상도 가져오기
        screen_w = ctypes.windll.user32.GetSystemMetrics(0)
        screen_h = ctypes.windll.user32.GetSystemMetrics(1)

        # 좌우 카메라 영상 합치기
        display_frame = cv2.hconcat([frame_l, frame_r])

        # 모니터 크기의 90% 안에 들어가도록 자동 축소
        h, w = display_frame.shape[:2]

        scale = min(
            (screen_w * 0.90) / w,
            (screen_h * 0.80) / h,
            1.0
        )

        new_w = int(w * scale)
        new_h = int(h * scale)

        display_frame = cv2.resize(
            display_frame,
            (new_w, new_h),
            interpolation=cv2.INTER_AREA
        )

        # 영상 창 크기 조절 가능하도록 설정
        cv2.namedWindow("left | right", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("left | right", new_w, new_h)

        # 영상 출력
        cv2.imshow("left | right", display_frame)

        key = cv2.waitKey(1) & 0xFF

        if key == 27:
            break
        if key == ord("r"):
            result, corners = None, None
        if key == ord(" "):
            corners = capture_corners(cap_l, cap_r, size)
            if corners is None:
                print("두 카메라 모두에서 보드 전체가 보이지 않습니다")
                continue
            result = solve_world(obj, corners[0], corners[1], K1, D1, K2, D2, stored_baseline_m)
            corners = (corners[0], result["corners_r"])
            print_report(result, stored_baseline_m)
        if key == ord("f") and corners is not None:
            corners = (corners[0][::-1], corners[1][::-1])
            result = solve_world(obj, corners[0], corners[1], K1, D1, K2, D2, stored_baseline_m)
            corners = (corners[0], result["corners_r"])
            print_report(result, stored_baseline_m)
        if key == ord("s") and result is not None:
            calib["P1"] = result["left"]["P"].tolist()
            calib["P2"] = result["right"]["P"].tolist()
            calib["world_camera_left_m"] = result["left"]["center"].tolist()
            calib["world_camera_right_m"] = result["right"]["center"].tolist()
            with open(args.output, "w") as f:
                yaml.dump(calib, f)
            print(f"저장 완료: {args.output}")
            break

    cap_l.release()
    cap_r.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()