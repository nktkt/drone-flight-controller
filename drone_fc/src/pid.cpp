/*
 * pid.cpp - PIDコントローラ (MultiWii風)
 *
 * P項: 角度誤差に比例
 * I項: 角度誤差の積分（ワインドアップ防止付き）
 * D項: ジャイロ角速度を直接使用（微分キック回避）
 *
 * MultiWii方式:
 *   Dにジャイロ角速度を直接使うことで、セットポイント変更時の
 *   微分キック（D-kick）を回避し、滑らかな応答を実現
 */

#include "pid.h"
#include "config.h"

void pidInit(PIDController *pid, float kp, float ki, float kd, float maxOut) {
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid->maxOutput = maxOut;
  pid->prevError = 0.0f;
  pid->integral  = 0.0f;
}

float pidCompute(PIDController *pid, float setpoint, float angle, float gyroRate, float dt) {
  float error = setpoint - angle;

  // P項: 角度誤差
  float pTerm = pid->kp * error;

  // I項: 誤差積分（dt考慮、ワインドアップ防止）
  // 大誤差時はI項蓄積を停止（error gating）
  if (error > -PID_IGATE_DEG && error < PID_IGATE_DEG) {
    pid->integral += pid->ki * error * dt;
  }
  if (pid->integral >  PID_ITERM_MAX) pid->integral =  PID_ITERM_MAX;
  if (pid->integral < -PID_ITERM_MAX) pid->integral = -PID_ITERM_MAX;
  float iTerm = pid->integral;

  // D項: ジャイロ角速度を直接使用（微分キック回避）
  // gyroRateは角速度なので、角度変化に対する減衰として機能
  float dTerm = pid->kd * gyroRate;

  // PID出力 = P + I - D
  // D項は減算（角速度が大きいほどブレーキをかける）
  float output = pTerm + iTerm - dTerm;

  // 出力リミット
  if (output >  pid->maxOutput) output =  pid->maxOutput;
  if (output < -pid->maxOutput) output = -pid->maxOutput;

  pid->prevError = error;
  return output;
}

void pidReset(PIDController *pid) {
  pid->prevError = 0.0f;
  pid->integral  = 0.0f;
}
