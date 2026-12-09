import yaml
import numpy as np

# 통신
UDP_HOST = "0.0.0.0"
UDP_PORT = 9000
WS_HOST = "0.0.0.0"
WS_PORT = 8000

# 카메라 (DRGO WC720 기준 — 30fps 한계)
CAM_LEFT_ID = 0
CAM_RIGHT_ID = 1
CAM_WIDTH = 1280
CAM_HEIGHT = 720
CAM_FPS = 30                         # DRGO WC720 최대 30fps
CAM_FOURCC = "MJPG"                  # 30fps에서도 MJPG가 USB 대역폭에 유리

# 카메라 수동 제어 (캘리브레이션 정합성의 핵심)
# - 오토포커스 켜져 있으면 캘리브레이션 시점과 측정 시점의 내부파라미터가 달라짐 → 삼각측량 무효
CAM_AUTOFOCUS = 0                    # 0: OFF (필수)
CAM_FOCUS = 100                      # 0~255, 실제 거리에 맞게 실험으로 결정
CAM_AUTO_EXPOSURE = 0.25             # 수동 모드 (Windows DirectShow 기준)
CAM_EXPOSURE = -7                    # -6 짧게 (값은 환경별 상이, 실험으로 결정)

# 위치 평활화 (30fps 노이즈 보완 — 캡스톤 핵심)
# POS_SMOOTH_WINDOW = 3                # 5 최근 N프레임 이동평균
POS_SMOOTH_WINDOW = 1      # 10장에서는 평균을 내면 궤적이 뒤처지고 뭉개짐

# HSV 색상 마스크 (형광 노랑 기준, 실제 공 색에 맞게 조정)
HSV_LOWER = np.array([30, 75, 90])     # 왼쪽: 공 H 36~45
HSV_LOWER_R = np.array([35, 75, 90])   # 오른쪽: 공 H 41~53
HSV_UPPER = np.array([60, 255, 255])   # 오른쪽 공(최대 53)까지 들어가게 45 → 60

# 상태 머신 임계값
ACC_RELEASE_THRESHOLD = 3.0 * 9.81   # 3g
ACC_IMPACT_THRESHOLD = 5.0 * 9.81    # 5g
POS_MOVE_THRESHOLD = 0.3              # m

# 캘리브레이션 로드
def load_calibration(path="calibration/stereo_params.yaml"):
    with open(path) as f:
        data = yaml.safe_load(f)
    return {k: np.array(v) for k, v in data.items()}