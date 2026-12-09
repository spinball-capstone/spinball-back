# spinball-back

IMU 센서와 스테레오 카메라로 공의 회전수와 궤적을 측정하는 시스템의 백엔드 서버입니다.
웹 화면은 [spinball-ui](https://github.com/spinball-capstone/spinball-ui) 저장소에 있습니다.

## 시스템 구성

```
MPU6050 ─I2C─ ESP32-C3 ─UDP(100Hz)─┐
                                   ├─ 백엔드(FastAPI) ─WebSocket─ 웹 화면(React)
웹캠 2대 (OpenCV 삼각측량) ─────────┘
```

- 회전수: 자이로 각속도로 계산. MPU6050 측정 상한은 ±2000°/s(약 333 RPM)
- 위치: 두 카메라에서 HSV 색 범위로 공을 찾고 삼각측량으로 3차원 좌표 계산

## 처리 내용

| 모듈 | 내용 |
|---|---|
| IMU 수신 | ESP32-C3가 보내는 센서값을 UDP 9000 포트로 수신 |
| 회전수·자세 | 각속도 크기로 RPM 계산, Madgwick 필터로 쿼터니언 추정 |
| 공 위치 | 카메라별 스레드로 최신 영상 수집, HSV 검출, 삼각측량, 재투영 검사로 잘못된 점 제거 |
| 상태 판정 | 가속도 크기로 공 상태 판정 (3g 넘으면 비행, 5g 넘으면 충돌) |
| 전송 | 결과를 CSV 한 줄로 묶어 WebSocket으로 전송 |

## 데이터 형식

WebSocket `/stream`(포트 8000)으로 CSV 한 줄씩 보냅니다.

```
T,state,speed,rpm,qx,qy,qz,qw,x,y,z
```

- `state`: `READY` / `WIND_UP` / `FLYING` / `IMPACT`
- `speed`: km/h, `x,y,z`: m
- 좌표계: x 던지는 방향, y 왼쪽, z 위쪽. 원점은 책상 위 체커보드의 첫 번째 코너

## 결과

- 회전수: 42~306 RPM 구간 8회 측정, 영상 실측 대비 평균 오차 1.31%, 최대 2.37%
- 카메라 캘리브레이션: 재투영 오차 1.0018px, 책상 기준 복원 오차 RMS 1.30mm

## 실행

카메라 제어에 DirectShow를 쓰므로 Windows에서 실행합니다.

```bash
python -m venv venv
venv\Scripts\activate
pip install -r requirements.txt
python main.py
```

포트, 카메라 번호, HSV 색 범위는 `config.py`에서 바꿉니다.
공 펌웨어(`firmware/esp32_imu.ino`)에는 Wi-Fi 이름, 비밀번호, 백엔드 노트북 IP를 넣고 업로드합니다.

```
ssid      = "Wi-Fi 이름"
password  = "Wi-Fi 비밀번호"
backendIP = "백엔드 노트북 IP"
```

## 캘리브레이션

카메라 위치를 바꾸면 최상위 폴더에서 차례로 실행합니다. 체커보드는 한 칸 39mm, 내부 코너 8×6개입니다.

```bash
python capture_pairs.py                                      # 체커보드 사진 쌍 촬영
python calib_stereo.py                                       # 렌즈·스테레오 캘리브레이션
python calibrate_world.py --square-mm 39 --cols 8 --rows 6   # 책상 기준 좌표계 설정
```

## 기술 스택

Python 3.12, FastAPI, Uvicorn, OpenCV, NumPy, AHRS(Madgwick), ESP32-C3(Arduino)

## 폴더 구조

```
├─ main.py              서버 실행, WebSocket /stream
├─ config.py            포트, 카메라, HSV 색 범위, 상태 판정 기준
├─ modules/             IMU 수신, 자세 추정, 공 검출, 상태 판정, 데이터 합치기
├─ calibration/         캘리브레이션 결과 (stereo_params.yaml, stereo_world.yaml)
├─ firmware/            공 내부 ESP32-C3 펌웨어
├─ capture_pairs.py     캘리브레이션 사진 촬영
├─ calib_stereo.py      렌즈·스테레오 캘리브레이션
├─ calibrate_world.py   책상 기준 좌표계 설정
├─ ball_detect.py       카메라별 공 검출 확인
└─ udp_check.py         UDP 수신 확인
```
