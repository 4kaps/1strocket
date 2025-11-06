#include <Wire.h>

// ===============================
// MPU6050 설정
// ===============================
#define MPU6050_ADDR 0x68
#define GYRO_SENS 131.0    // ±250°/s
#define ACC_SENS 16384.0   // ±2g

// ===============================
// 상보필터 및 보정 파라미터
// ===============================
const float ALPHA = 0.995;     // 0.9~0.98: 가속도 신뢰도 조정
const float BETA  = 0.005;   // 동적 바이어스 학습률 (0.0001~0.001 권장)
const int CAL_SAMPLES = 2000; // 초기 캘리브레이션 샘플 수

// ===============================
// 전역 변수
// ===============================
int16_t ax_raw, ay_raw, az_raw;
int16_t gx_raw, gy_raw, gz_raw;

float gx_bias = 0, gy_bias = 0, gz_bias = 0;  // 자이로 바이어스
float roll = 0, pitch = 0;                     // 필터 결과
unsigned long lastMicros;

// ===============================
// 함수 선언
// ===============================
void initMPU6050();
void readSensorRaw();
void readGyroRaw(float* gx, float* gy, float* gz);
void readAccel(float* ax, float* ay, float* az);
void calibrateGyro();

// ===============================
// setup
// ===============================
void setup() {
  Serial.begin(115200);
  Wire.begin();
  initMPU6050();
  delay(1000);
  calibrateGyro();
  lastMicros = micros();
  Serial.println("Calibration done!");
}

// ===============================
// loop
// ===============================
void loop() {
  unsigned long now = micros();
  float dt = (now - lastMicros) * 1e-6f;
  if (dt <= 0 || dt > 0.1f) { lastMicros = now; return; } // 타이밍 이상 방지
  lastMicros = now;

  // 센서 읽기
  readSensorRaw();
  float ax = (float)ax_raw / ACC_SENS - 0.14;
  float ay = (float)ay_raw / ACC_SENS;
  float az = (float)az_raw / ACC_SENS - 0.05;
  float gx = (float)gx_raw / GYRO_SENS;
  float gy = (float)gy_raw / GYRO_SENS;
  float gz = (float)gz_raw / GYRO_SENS;

  // 자이로 바이어스 보정
  gx -= gx_bias;
  gy -= gy_bias;
  gz -= gz_bias;

  // 자이로 적분 → 각도
  roll  += gx * dt;
  pitch -= gy * dt;

  // 가속도 기반 각도 계산
  float roll_acc  = atan2(ay, az) * RAD_TO_DEG;
  float pitch_acc = atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG;

  // 상보필터 적용
  roll  = ALPHA * roll  + (1.0 - ALPHA) * roll_acc;
  pitch = ALPHA * pitch + (1.0 - ALPHA) * pitch_acc;

  // 정지 상태 판단 → 동적 바이어스 보정
  float accel_mag = sqrt(ax * ax + ay * ay + az * az);
  if (fabs(accel_mag - 1.0f) < 0.03f && fabs(gx) < 1.0f && fabs(gy) < 1.0f && fabs(gz) < 1.0f) {
    gx_bias = gx_bias * (1 - BETA) + (gx + gx_bias) * BETA;
    gy_bias = gy_bias * (1 - BETA) + (gy + gy_bias) * BETA;
    gz_bias = gz_bias * (1 - BETA) + (gz + gz_bias) * BETA;
  }

  // 출력
  Serial.print("a/g:\t");
  Serial.print(ax, 2); Serial.print("\t");
  Serial.print(ay, 2); Serial.print("\t");
  Serial.print(az, 2); Serial.print("\t");
  Serial.print(gx_raw); Serial.print("\t");
  Serial.print(gy_raw); Serial.print("\t");
  Serial.print(gz_raw); Serial.print("\t| ");
  Serial.print("Roll: "); Serial.print(roll, 2);
  Serial.print("°\tPitch: "); Serial.print(pitch, 2);
  Serial.println("°");

  delay(10); // 출력 안정화용 (100Hz 근처)
}

// ===============================
// MPU6050 초기화
// ===============================
void initMPU6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B);  // PWR_MGMT_1
  Wire.write(0x00);  // sleep 해제
  Wire.endTransmission(true);

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1B);  // GYRO_CONFIG
  Wire.write(0x00);  // ±250°/s
  Wire.endTransmission(true);

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1C);  // ACCEL_CONFIG
  Wire.write(0x00);  // ±2g
  Wire.endTransmission(true);
}

// ===============================
// 센서 원시 데이터 읽기
// ===============================
void readSensorRaw() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDR, 14, true);

  ax_raw = (Wire.read() << 8) | Wire.read();
  ay_raw = (Wire.read() << 8) | Wire.read();
  az_raw = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // 온도값 스킵
  gx_raw = (Wire.read() << 8) | Wire.read();
  gy_raw = (Wire.read() << 8) | Wire.read();
  gz_raw = (Wire.read() << 8) | Wire.read();
}

// ===============================
// 자이로 캘리브레이션 (정지 상태 평균)
// ===============================
void calibrateGyro() {
  long gx_sum = 0, gy_sum = 0, gz_sum = 0;
  Serial.println("Calibrating gyro... Keep sensor still!");
  for (int i = 0; i < CAL_SAMPLES; i++) {
    readSensorRaw();
    gx_sum += gx_raw;
    gy_sum += gy_raw;
    gz_sum += gz_raw;
    delay(1);
  }
  gx_bias = (gx_sum / (float)CAL_SAMPLES) / GYRO_SENS;
  gy_bias = (gy_sum / (float)CAL_SAMPLES) / GYRO_SENS;
  gz_bias = (gz_sum / (float)CAL_SAMPLES) / GYRO_SENS;
}
