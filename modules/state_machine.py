import time
import config

class StateMachine:
    def __init__(self):
        self.state = "READY"
        self.last_change_time = time.time()
        self.flying_start_pos = None
        self.last_pos = None
    
    def update(self, acc_mag, current_pos):
        """
        acc_mag: 가속도 크기 (m/s²)
        current_pos: 현재 위치 (x, y, z)
        """
        now = time.time()
        
        if self.state == "READY":
            # 가속도 스파이크 + 위치 이동 검출 → FLYING
            if acc_mag > config.ACC_RELEASE_THRESHOLD:
                self.state = "FLYING"
                self.flying_start_pos = current_pos
                self.last_change_time = now
        
        elif self.state == "FLYING":
            # IMPACT 검출
            if acc_mag > config.ACC_IMPACT_THRESHOLD and (now - self.last_change_time) > 0.2:
                self.state = "IMPACT"
                self.last_change_time = now
            # 너무 오래 FLYING이면 자동 종료
            elif (now - self.last_change_time) > 3.0:
                self.state = "READY"
                self.last_change_time = now
        
        elif self.state == "IMPACT":
            # 0.5초 후 READY로 복귀
            if (now - self.last_change_time) > 0.5:
                self.state = "READY"
                self.last_change_time = now
        
        self.last_pos = current_pos
        return self.state