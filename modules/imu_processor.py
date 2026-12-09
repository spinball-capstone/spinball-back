import numpy as np
from ahrs.filters import Madgwick
import math

class IMUProcessor:
    def __init__(self, sample_rate_hz=100.0):
        self.madgwick = Madgwick(frequency=sample_rate_hz)
        self.q = np.array([1.0, 0.0, 0.0, 0.0])  # [w, x, y, z]
        self.last_acc_mag = 9.81
    
    def update(self, acc, gyro):
        """
        acc: (ax, ay, az) m/s²
        gyro: (gx, gy, gz) °/s
        returns: quaternion (qx, qy, qz, qw), rpm, acc_magnitude
        """
        gyro_rad = np.radians(gyro)
        acc_np = np.array(acc)
        
        # Madgwick 필터 업데이트
        self.q = self.madgwick.updateIMU(q=self.q, gyr=gyro_rad, acc=acc_np)
        
        # RPM 계산
        gyro_mag_dps = math.sqrt(gyro[0]**2 + gyro[1]**2 + gyro[2]**2)
        rpm = gyro_mag_dps / 360.0 * 60.0
        
        # 가속도 크기 (상태 머신용)
        acc_mag = math.sqrt(acc[0]**2 + acc[1]**2 + acc[2]**2)
        self.last_acc_mag = acc_mag
        
        # Quaternion 순서 변환: [w,x,y,z] → (x,y,z,w)
        qw, qx, qy, qz = self.q
        
        return {
            "quat": (qx, qy, qz, qw),
            "rpm": rpm,
            "acc_mag": acc_mag,
        }