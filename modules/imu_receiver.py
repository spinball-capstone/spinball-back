import asyncio
import socket
import time

async def imu_receiver_loop(imu_queue: asyncio.Queue, host: str, port: int):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setblocking(False)
    loop = asyncio.get_event_loop()

    try:
        # 이전 연결이 포트를 놓을 때까지 기다린다. 다른 탭이 쓰고 있으면 계속 알려 준다
        while True:
            try:
                sock.bind((host, port))
                break
            except OSError as e:
                print(f"[IMU] UDP port {port} busy: {e}")
                await asyncio.sleep(0.5)

        print(f"[IMU] UDP listening on {host}:{port}")

        while True:
            try:
                data, _ = await loop.sock_recvfrom(sock, 1024)
                timestamp = time.time()

                text = data.decode().strip()
                parts = text.split(",")

                # 6필드(최소 펌웨어) 또는 9필드(03 정식 펌웨어) 모두 호환
                if len(parts) == 6:
                    ax, ay, az, gx, gy, gz = map(float, parts)
                    seq, t_device, flags = -1, timestamp, 0
                elif len(parts) == 9:
                    seq = int(parts[0])
                    t_device = int(parts[1]) / 1e6          # ESP32 micros() → 초
                    ax, ay, az = map(float, parts[2:5])
                    gx, gy, gz = map(float, parts[5:8])
                    flags = int(parts[8])
                else:
                    continue

                await imu_queue.put({
                    "t": timestamp,
                    "seq": seq,
                    "t_device": t_device,
                    "flags": flags,
                    "acc": (ax, ay, az),
                    "gyro": (gx, gy, gz),
                })
            except Exception as e:
                print(f"[IMU] Error: {e}")
                await asyncio.sleep(0.01)
    finally:
        sock.close()