/*
 * imu.cpp - MPU6050 IMUドライバ + 相補フィルタ姿勢推定
 *
 * 相補フィルタ:
 *   angle = α × (angle + gyro × dt) + (1-α) × accelAngle
 *   α = 0.996 → ジャイロ重視、加速度でドリフト補正
 */

#include "imu.h"
#include "config.h"
#include <Wire.h>

// ジャイロキャリブレーションオフセット
static float gyroCalX = 0.0f;
static float gyroCalY = 0.0f;
static float gyroCalZ = 0.0f;

// 生データ
static int16_t rawAccX, rawAccY, rawAccZ;
static int16_t rawGyroX, rawGyroY, rawGyroZ;

// フィルタ後の姿勢角
static float filtRoll  = 0.0f;
static float filtPitch = 0.0f;
static float filtYaw   = 0.0f;

// ジャイロ角速度 [°/s]
static float curGyroRoll  = 0.0f;
static float curGyroPitch = 0.0f;
static float curGyroYaw   = 0.0f;

// タイミング
static unsigned long prevTime = 0;

// ============================================================
//  MPU6050レジスタ書き込み/読み取り
// ============================================================

static void mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

static uint8_t mpuReadReg(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1);
  return Wire.read();
}

// ============================================================
//  初期化
// ============================================================

bool imuInit() {
  // MPU6050 WHO_AM_I チェック
  uint8_t whoami = mpuReadReg(0x75);
  if (whoami != 0x68) {
    return false;
  }

  // デバイスリセット
  mpuWriteReg(0x6B, 0x80);
  delay(100);

  // スリープ解除、内部8MHzクロック
  mpuWriteReg(0x6B, 0x00);
  delay(10);

  // DLPF設定: 44Hz帯域 (ノイズ低減)
  mpuWriteReg(0x1A, 0x03);

  // ジャイロ: ±500°/s
  mpuWriteReg(0x1B, 0x08);

  // 加速度計: ±8g
  mpuWriteReg(0x1C, 0x10);

  // サンプルレート: 1kHz / (1+3) = 250Hz
  mpuWriteReg(0x19, 0x03);

  prevTime = micros();
  return true;
}

// ============================================================
//  生データ読み取り
// ============================================================

static void readRawData() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);  // ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14);

  // 高バイト→低バイトの順で読み取り（評価順序を保証）
  uint8_t buf[14];
  for (uint8_t i = 0; i < 14; i++) {
    buf[i] = Wire.read();
  }
  rawAccX  = ((int16_t)buf[0]  << 8) | buf[1];
  rawAccY  = ((int16_t)buf[2]  << 8) | buf[3];
  rawAccZ  = ((int16_t)buf[4]  << 8) | buf[5];
  // buf[6], buf[7] = 温度（スキップ）
  rawGyroX = ((int16_t)buf[8]  << 8) | buf[9];
  rawGyroY = ((int16_t)buf[10] << 8) | buf[11];
  rawGyroZ = ((int16_t)buf[12] << 8) | buf[13];
}

// ============================================================
//  キャリブレーション
// ============================================================

void imuCalibrate() {
  float sumX = 0, sumY = 0, sumZ = 0;

  for (int i = 0; i < GYRO_CAL_SAMPLES; i++) {
    readRawData();
    sumX += rawGyroX;
    sumY += rawGyroY;
    sumZ += rawGyroZ;
    delayMicroseconds(500);
  }

  gyroCalX = sumX / GYRO_CAL_SAMPLES;
  gyroCalY = sumY / GYRO_CAL_SAMPLES;
  gyroCalZ = sumZ / GYRO_CAL_SAMPLES;

  // 加速度計から初期角度を設定
  readRawData();
  float accX = rawAccX / ACCEL_SENSITIVITY;
  float accY = rawAccY / ACCEL_SENSITIVITY;
  float accZ = rawAccZ / ACCEL_SENSITIVITY;

  filtRoll  = atan2(accY, accZ) * 180.0f / M_PI;
  filtPitch = atan2(-accX, sqrt(accY * accY + accZ * accZ)) * 180.0f / M_PI;
  filtYaw   = 0.0f;

  prevTime = micros();
}

// ============================================================
//  IMU更新 (相補フィルタ)
// ============================================================

void imuUpdate() {
  readRawData();

  unsigned long now = micros();
  float dt = (now - prevTime) / 1000000.0f;
  prevTime = now;

  // dt異常値ガード
  if (dt <= 0.0f || dt > 0.05f) {
    dt = 0.004f;  // 250Hzのデフォルト
  }

  // ジャイロ角速度 [°/s] (キャリブレーション補正済み)
  curGyroRoll  = (rawGyroX - gyroCalX) / GYRO_SENSITIVITY;
  curGyroPitch = (rawGyroY - gyroCalY) / GYRO_SENSITIVITY;
  curGyroYaw   = (rawGyroZ - gyroCalZ) / GYRO_SENSITIVITY;

  // 加速度計からの角度
  float accX = rawAccX / ACCEL_SENSITIVITY;
  float accY = rawAccY / ACCEL_SENSITIVITY;
  float accZ = rawAccZ / ACCEL_SENSITIVITY;

  float accRoll  = atan2(accY, accZ) * 180.0f / M_PI;
  float accPitch = atan2(-accX, sqrt(accY * accY + accZ * accZ)) * 180.0f / M_PI;

  // 相補フィルタ
  filtRoll  = COMPLEMENTARY_ALPHA * (filtRoll  + curGyroRoll  * dt)
            + (1.0f - COMPLEMENTARY_ALPHA) * accRoll;
  filtPitch = COMPLEMENTARY_ALPHA * (filtPitch + curGyroPitch * dt)
            + (1.0f - COMPLEMENTARY_ALPHA) * accPitch;

  // Yawはジャイロ積分のみ（磁気センサなし）
  filtYaw  += curGyroYaw * dt;

  // Yawを±180°に正規化
  if (filtYaw > 180.0f)  filtYaw -= 360.0f;
  if (filtYaw < -180.0f) filtYaw += 360.0f;
}

// ============================================================
//  データ取得
// ============================================================

void imuGetAngles(float *roll, float *pitch, float *yaw) {
  *roll  = filtRoll;
  *pitch = filtPitch;
  *yaw   = filtYaw;
}

void imuGetGyro(float *gRoll, float *gPitch, float *gYaw) {
  *gRoll  = curGyroRoll;
  *gPitch = curGyroPitch;
  *gYaw   = curGyroYaw;
}
