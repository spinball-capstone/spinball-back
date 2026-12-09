import asyncio
import time
import math
from collections import deque

class Fusion:
    def __init__(self, imu_processor, state_machine, imu_queue, vision_queue):
        self.imu_proc = imu_processor
        self.state_machine = state_machine
        self.imu_queue = imu_queue
        self.vision_queue = vision_queue
        
        self.imu_buffer = deque(maxlen=50)
        self.vision_buffer = deque(maxlen=30)
        
        self.current_quat = (0.0, 0.0, 0.0, 1.0)
        self.current_rpm = 0.0
        self.current_acc_mag = 9.81
        self.current_pos = (0.0, 0.0, 1.5)
    
    async def run(self, websocket):
        """60Hz로 데이터 융합 후 WebSocket 전송"""
        while True:
            peak_acc_mag = self.current_acc_mag

            # IMU 큐 비우기 (모두 처리)
            while not self.imu_queue.empty():
                imu_data = await self.imu_queue.get()
                self.imu_buffer.append(imu_data)
                # IMU 처리
                result = self.imu_proc.update(imu_data["acc"], imu_data["gyro"])
                self.current_quat = result["quat"]
                self.current_rpm = result["rpm"]
                self.current_acc_mag = result["acc_mag"]
                peak_acc_mag = max(peak_acc_mag, result["acc_mag"])
            
            # 비전 큐 비우기
            while not self.vision_queue.empty():
                v_data = self.vision_queue.get_nowait()
                self.vision_buffer.append(v_data)
                self.current_pos = v_data["pos"]
            
            # 속도 계산 (비전 위치 미분)
            speed_kmh = self._calc_speed()
            
            # 상태 업데이트
            state = self.state_machine.update(peak_acc_mag, self.current_pos)
            
            # CSV 패킷 생성
            x, y, z = self.current_pos
            qx, qy, qz, qw = self.current_quat
            
            csv = (
                f"T,{state},{speed_kmh:.1f},{self.current_rpm:.0f},"
                f"{qx:.3f},{qy:.3f},{qz:.3f},{qw:.3f},"
                f"{x:.3f},{y:.3f},{z:.3f}"
            )
            
            try:
                await websocket.send_text(csv)
            except Exception:
                break
            
            await asyncio.sleep(1/60)
    
    def _calc_speed(self):
        if len(self.vision_buffer) < 2:
            return 0.0
        p1 = self.vision_buffer[-2]
        p2 = self.vision_buffer[-1]
        if time.time() - p2["t"] > 0.2:
            return 0.0
        dt = p2["t"] - p1["t"]
        if dt <= 0:
            return 0.0
        dx = p2["pos"][0] - p1["pos"][0]
        dy = p2["pos"][1] - p1["pos"][1]
        dz = p2["pos"][2] - p1["pos"][2]
        dist = math.sqrt(dx*dx + dy*dy + dz*dz)
        speed_ms = dist / dt
        return speed_ms * 3.6