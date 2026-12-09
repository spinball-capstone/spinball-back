import cv2
import os
import config

os.makedirs("calibration/left", exist_ok=True)
os.makedirs("calibration/right", exist_ok=True)

cap_left = cv2.VideoCapture(config.CAM_LEFT_ID, cv2.CAP_DSHOW)
cap_right = cv2.VideoCapture(config.CAM_RIGHT_ID, cv2.CAP_DSHOW)

for cap in (cap_left, cap_right):
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*config.CAM_FOURCC))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, config.CAM_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.CAM_HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, config.CAM_FPS)
    cap.set(cv2.CAP_PROP_AUTOFOCUS, config.CAM_AUTOFOCUS)
    cap.set(cv2.CAP_PROP_FOCUS, config.CAM_FOCUS)
    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, config.CAM_AUTO_EXPOSURE)
    cap.set(cv2.CAP_PROP_EXPOSURE, config.CAM_EXPOSURE)

count = 0
print("스페이스바: 저장 / ESC: 종료")

while True:
    cap_left.grab()
    cap_right.grab()
    ret_l, frame_l = cap_left.retrieve()
    ret_r, frame_r = cap_right.retrieve()
    if not (ret_l and ret_r):
        continue

    combined = cv2.hconcat([frame_l, frame_r])
    h, w = frame_l.shape[:2]
    cv2.putText(combined, f"{w}x{h}  Captured: {count}", (10, 40),
                cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 3)
    # 화면 표시만 줄이고, 저장은 원본 크기로 한다
    cv2.imshow("Calibration Pairs", cv2.resize(combined, None, fx=0.5, fy=0.5))

    key = cv2.waitKey(1)
    if key == ord(' '):
        cv2.imwrite(f"calibration/left/{count:02d}.png", frame_l)
        cv2.imwrite(f"calibration/right/{count:02d}.png", frame_r)
        count += 1
        print(f"Saved pair {count}")
    elif key == 27:
        break

cap_left.release()
cap_right.release()
cv2.destroyAllWindows()