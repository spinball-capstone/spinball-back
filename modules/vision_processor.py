import cv2
import numpy as np
import time
import threading
from collections import deque
from queue import Queue
import config

# 빠르게 던진 공은 노출 시간 동안 번져서 타원으로 찍힌다. 둥근 정도 기준을 낮춰 살린다
BALL_MIN_FILL = 0.4
# 두 웹캠은 같은 순간을 찍지 않는다(초당 10장이면 최대 약 1/20초 차이). 빠른 공은 그만큼 위치가 어긋나므로 여유를 둔다
MAX_REPROJ_PX = 25.0


class LatestFrameReader:
    """카메라 한 대를 별도 스레드에서 계속 읽어 가장 최근 프레임만 남긴다.

    두 카메라를 번갈아 grab하면, 빠른 카메라(30장)의 프레임이 드라이버 버퍼에 쌓여
    느린 카메라(10장)와 수백 ms 차이 나는 옛 프레임끼리 짝지어진다.
    던진 공은 그동안 수십 cm를 움직이므로, 좌우 차이(시차)가 틀어져 거리(깊이) 방향 위치가 크게 튄다.
    """

    def __init__(self, cap):
        self.cap = cap
        self.lock = threading.Lock()
        self.frame = None
        self.time = 0.0
        self.count = 0
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while self.running:
            ok, frame = self.cap.read()
            if not ok:
                continue
            now = time.time()
            with self.lock:
                self.frame, self.time, self.count = frame, now, self.count + 1

    def latest(self):
        with self.lock:
            return self.frame, self.time, self.count

    def stop(self):
        self.running = False
        self.thread.join()


class VisionProcessor:
    def __init__(self, calib_data: dict, vision_queue: Queue):
        self.calib = calib_data
        self.vision_queue = vision_queue
        self.running = False
        self.thread = None
        # 30fps 노이즈 보완용 위치 평활화 버퍼
        self.pos_smooth = deque(maxlen=config.POS_SMOOTH_WINDOW)

        self.last_lost_log = 0.0
        # 1초마다 어느 단계에서 공을 놓치는지 출력하기 위한 횟수
        self.stats = {"frames": 0, "L": 0, "R": 0, "both": 0, "rejected": 0, "sent": 0, "gap_ms": 0.0}
    
    def start(self):
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()
    
    def stop(self):
        self.running = False
        if self.thread:
            self.thread.join()
    
    def _configure_camera(self, cap):
        """DRGO WC720 30fps + 수동 잠금 일괄 설정"""
        # DirectShow는 형식(MJPG)을 크기·FPS보다 먼저 설정하면 무시하고 무압축(YUY2)으로 보낸다.
        # 무압축 1280x720은 USB 대역폭 때문에 초당 약 13장이 한계라, 크기 → FPS → 형식 순서로 설정한다
        fourcc = cv2.VideoWriter_fourcc(*config.CAM_FOURCC)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH,  config.CAM_WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.CAM_HEIGHT)
        cap.set(cv2.CAP_PROP_FPS, config.CAM_FPS)
        cap.set(cv2.CAP_PROP_FOURCC, fourcc)
        # ★ 캘리브레이션 정합성 핵심 — 오토포커스/노출 OFF
        cap.set(cv2.CAP_PROP_AUTOFOCUS, config.CAM_AUTOFOCUS)
        cap.set(cv2.CAP_PROP_FOCUS, config.CAM_FOCUS)
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, config.CAM_AUTO_EXPOSURE)
        cap.set(cv2.CAP_PROP_EXPOSURE, config.CAM_EXPOSURE)
        # 위 설정 뒤에 형식이 다시 풀리는 카메라가 있어 한 번 더 지정한다 (실측: 이 순서에서만 MJPG 30장)
        cap.set(cv2.CAP_PROP_FOURCC, fourcc)
    
    def _loop(self):
        # Windows에서는 cv2.CAP_DSHOW 백엔드가 카메라 제어 명령에 안정적
        cap_l = cv2.VideoCapture(config.CAM_LEFT_ID, cv2.CAP_DSHOW)
        cap_r = cv2.VideoCapture(config.CAM_RIGHT_ID, cv2.CAP_DSHOW)
        self._configure_camera(cap_l)
        self._configure_camera(cap_r)
        
        # 실측 FPS 출력 — 30 부근이어야 정상
        print(f"[VISION] Cameras opened — actual FPS: "
              f"L={cap_l.get(cv2.CAP_PROP_FPS):.1f}, "
              f"R={cap_r.get(cv2.CAP_PROP_FPS):.1f}")
        
        reader_l = LatestFrameReader(cap_l)
        reader_r = LatestFrameReader(cap_r)
        used_l = used_r = 0

        while self.running:
            # 두 카메라 모두 새 프레임이 들어왔을 때만, 각자의 가장 최근 프레임끼리 짝짓는다
            frame_l, time_l, count_l = reader_l.latest()
            frame_r, time_r, count_r = reader_r.latest()
            if count_l == used_l or count_r == used_r:
                time.sleep(0.002)
                continue
            used_l, used_r = count_l, count_r
            timestamp = max(time_l, time_r)

            center_l = self._find_ball(frame_l)
            center_r = self._find_ball(frame_r, config.HSV_LOWER_R)
            self._log_stats(timestamp)
            self.stats["frames"] += 1
            self.stats["gap_ms"] += abs(time_l - time_r) * 1000
            self.stats["L"] += center_l is not None
            self.stats["R"] += center_r is not None

            if center_l is None or center_r is None:
                # 놓친 동안의 옛 위치가 평균에 섞이지 않게 비운다
                self.pos_smooth.clear()
                continue
            self.stats["both"] += 1

            # 삼각측량
            point_3d = self._triangulate(center_l, center_r)
            if point_3d is None:
                self.stats["rejected"] += 1
                continue
            self.stats["sent"] += 1

            x, y, z = point_3d
            
            # 30fps 노이즈 보완 — 최근 N프레임 이동평균
            self.pos_smooth.append((x, y, z))
            xs = float(np.mean([p[0] for p in self.pos_smooth]))
            ys = float(np.mean([p[1] for p in self.pos_smooth]))
            zs = float(np.mean([p[2] for p in self.pos_smooth]))
            
            try:
                self.vision_queue.put_nowait({
                    "t": timestamp,
                    "pos": (xs, ys, zs),
                    "pos_raw": (x, y, z),    # 디버깅·검증용
                })
            except Exception:
                pass
        
        reader_l.stop()
        reader_r.stop()
        cap_l.release()
        cap_r.release()

    def _log_stats(self, now):
        """1초마다: 처리한 프레임 수, 왼쪽/오른쪽/양쪽에서 공을 찾은 수, 검사에서 버린 수, 보낸 수"""
        if now - self.last_lost_log < 1.0:
            return
        s = self.stats
        # 공이 아예 안 보이는 동안에는 출력하지 않는다
        if s["L"] or s["R"]:
            gap = s["gap_ms"] / s["frames"] if s["frames"] else 0.0
            print(f"[VISION] 1초: 프레임 {s['frames']}  L {s['L']}  R {s['R']}  "
                  f"양쪽 {s['both']}  검사 탈락 {s['rejected']}  전송 {s['sent']}  "
                  f"좌우 시간차 {gap:.0f}ms")
        self.last_lost_log = now
        for key in s:
            s[key] = 0
    
    def _find_ball(self, frame, hsv_lower=None, return_mask=False):
        """HSV 마스크 후 둥근 덩어리 중 가장 큰 것의 중심점 (u, v) 반환"""
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower = config.HSV_LOWER if hsv_lower is None else hsv_lower
        mask = cv2.inRange(hsv, lower, config.HSV_UPPER)

        # 노이즈 제거
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, hierarchy = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        for c in contours:
            area = cv2.contourArea(c)
            if area < 30:  # 너무 작으면 무시
                continue
            (u, v), r = cv2.minEnclosingCircle(c)
            if r > 100:  # 공보다 훨씬 큰 덩어리(벽, 문틀)는 무시
                continue
            # 덩어리가 외접원을 얼마나 채우는지: 공은 약 0.7 이상, 길쭉한 문틀·벽 조각은 작다
            if area / (np.pi * r * r) < BALL_MIN_FILL:
                continue
            if best is None or area > best[0]:
                best = (area, u, v)

        center = None if best is None else (best[1], best[2])
        return (center, mask) if return_mask else center
    
    def _triangulate(self, p_left, p_right):
        """좌우 픽셀 좌표로부터 3D 월드 좌표 (x, y, z) 계산"""
        K1, D1 = self.calib["K1"], self.calib["D1"]
        K2, D2 = self.calib["K2"], self.calib["D2"]
        pts_l = cv2.undistortPoints(np.array([[p_left]], dtype=np.float64), K1, D1, P=K1).reshape(2, 1)
        pts_r = cv2.undistortPoints(np.array([[p_right]], dtype=np.float64), K2, D2, P=K2).reshape(2, 1)
        # pts_l = np.array([[p_left[0]], [p_left[1]]], dtype=np.float64)
        # pts_r = np.array([[p_right[0]], [p_right[1]]], dtype=np.float64)
        
        point_4d = cv2.triangulatePoints(
            self.calib["P1"], self.calib["P2"],
            pts_l, pts_r
        )
        # 동차 좌표 → 일반 좌표
        point_3d = point_4d[:3] / point_4d[3]

        # 두 카메라가 서로 다른 물체를 잡았으면 다시 투영했을 때 위치가 크게 어긋난다
        homogeneous = np.vstack((point_3d, [[1.0]]))
        for P, pts in ((self.calib["P1"], pts_l), (self.calib["P2"], pts_r)):
            projected = P @ homogeneous
            if projected[2, 0] <= 0:  # 카메라 뒤쪽 점
                return None
            if np.linalg.norm(projected[:2, 0] / projected[2, 0] - pts[:, 0]) > MAX_REPROJ_PX:
                return None
        return tuple(point_3d.flatten())