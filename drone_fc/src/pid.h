/*
 * pid.h - PIDコントローラ
 */
#ifndef PID_H
#define PID_H

#include <Arduino.h>

typedef struct {
  float kp;
  float ki;
  float kd;
  float maxOutput;

  float prevError;
  float integral;
} PIDController;

// PID初期化
void pidInit(PIDController *pid, float kp, float ki, float kd, float maxOut);

// PID演算
// setpoint: 目標角度, angle: 現在角度, gyroRate: ジャイロ角速度, dt: ループ間隔[s]
// 戻り値: PID出力
float pidCompute(PIDController *pid, float setpoint, float angle, float gyroRate, float dt);

// PIDリセット（積分・微分リセット）
void pidReset(PIDController *pid);

#endif // PID_H
