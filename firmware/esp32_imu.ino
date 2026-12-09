#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
// #include <MPU6050.h>

// ===== WiFi 설정 =====
const char* ssid = "";
const char* password = "";

// ===== 백엔드 노트북 IP (ipconfig/ifconfig로 확인) =====
const char* backendIP = "";  // 본인 노트북 IP로 수정
const int backendPort = 9000;

WiFiUDP udp;
// MPU6050 mpu;

const int MPU_ADDR = 0x68;
const int SAMPLE_RATE_HZ = 100;
const int SAMPLE_INTERVAL_MS = 1000 / SAMPLE_RATE_HZ;
unsigned long lastSampleTime = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  // mpu.initialize();

  // 1. MPU-6050 깨우기 (검증된 방식)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); 
  Wire.write(0);    
  Wire.endTransmission(true);
  
  // if (!mpu.testConnection()) {
  //   Serial.println("MPU6050 connection failed");
  //   while (1);
  // }
  
  // // 자이로 ±2000°/s, 가속도 ±16g로 설정 (최대 범위)
  // mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_2000);
  // mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_16);

  // 2. 자이로스코프 측정 범위 설정 (±2000°/s)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B); 
  Wire.write(0x18); 
  Wire.endTransmission(true);

  // 3. 가속도계 측정 범위 설정 (±16g)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C); 
  Wire.write(0x18); 
  Wire.endTransmission(true);

  Serial.println("MPU6050 Initialized Successfully (Raw Wire Mode)!");
  
  // 4. 와이파이 연결
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected. IP: " + WiFi.localIP().toString());
}

void loop() {
  unsigned long now = millis();
  if (now - lastSampleTime < SAMPLE_INTERVAL_MS) return;
  lastSampleTime = now;

  // 5. 센서 데이터 읽기 (검증된 방식)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  int16_t ax = Wire.read() << 8 | Wire.read();
  int16_t ay = Wire.read() << 8 | Wire.read();
  int16_t az = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read(); // 온도 데이터 패스
  int16_t gx = Wire.read() << 8 | Wire.read();
  int16_t gy = Wire.read() << 8 | Wire.read();
  int16_t gz = Wire.read() << 8 | Wire.read();
  
  // int16_t ax, ay, az, gx, gy, gz;
  // mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  
  // 스케일 변환
  // 가속도: ±16g → m/s² (1g = 9.81, raw scale = 2048 LSB/g)
  float ax_ms2 = (ax / 2048.0) * 9.81;
  float ay_ms2 = (ay / 2048.0) * 9.81;
  float az_ms2 = (az / 2048.0) * 9.81;
  
  // 자이로: ±2000°/s (raw scale = 16.4 LSB/(°/s))
  float gx_dps = gx / 16.4;
  float gy_dps = gy / 16.4;
  float gz_dps = gz / 16.4;
  
  // CSV 포맷으로 UDP 전송: "ax,ay,az,gx,gy,gz\n"
  char buf[128];
  snprintf(buf, sizeof(buf), "%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n",
           ax_ms2, ay_ms2, az_ms2, gx_dps, gy_dps, gz_dps);
  
  udp.beginPacket(backendIP, backendPort);
  udp.print(buf);
  udp.endPacket();
}