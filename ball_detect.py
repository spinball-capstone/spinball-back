import cv2
import numpy as np

import config
from modules.vision_processor import VisionProcessor

vp = VisionProcessor({}, None)  # 검출 함수(_find_ball)와 카메라 설정만 쓴다
caps = [cv2.VideoCapture(i, cv2.CAP_DSHOW) for i in (config.CAM_LEFT_ID, config.CAM_RIGHT_ID)]
for cap in caps:
    vp._configure_camera(cap)

print("ESC: 종료")
while True:
    for cap in caps:
        cap.grab()
    views = []
    for name, cap in zip(("LEFT", "RIGHT"), caps):
        ok, frame = cap.retrieve()
        if not ok:
            break
        lower = config.HSV_LOWER_R if name == "RIGHT" else None
        center, mask = vp._find_ball(frame, lower, return_mask=True)
        if center is not None:
            cv2.circle(frame, (int(center[0]), int(center[1])), 25, (0, 0, 255), 3)
            status, color = f"{name}: FOUND", (0, 255, 0)
        else:
            status, color = f"{name}: LOST", (0, 0, 255)
        cv2.putText(frame, status, (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 2, color, 4)
        views.append(cv2.vconcat([frame, cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)]))
    if len(views) == 2:
        # 위: 카메라 화면, 아래: 노란색 마스크 (흰색 = 공으로 인식될 수 있는 영
        cv2.imshow("left | right", cv2.resize(cv2.hconcat(views), None, fx=0.4, fy=0.4))
    if cv2.waitKey(1) == 27:
        break

for cap in caps:
    cap.release()
cv2.destroyAllWindows()