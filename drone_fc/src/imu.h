/*
 * imu.h - MPU6050 IMUドライバ + 相補フィルタ姿勢推定
 */
#ifndef IMU_H
#define IMU_H

#include <Arduino.h>

// IMU初期化 (true=成功)
bool imuInit();

// ジャイロキャリブレーション（静止状態で呼ぶ）
void imuCalibrate();

// IMUデータ更新（毎ループ呼ぶ）
void imuUpdate();

// 姿勢角度取得 [度]
void imuGetAngles(float *roll, float *pitch, float *yaw);

// ジャイロ角速度取得 [°/s]
void imuGetGyro(float *gRoll, float *gPitch, float *gYaw);

#endif // IMU_H
