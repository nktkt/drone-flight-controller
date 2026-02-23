/*
 * motors.h - ESCモーター制御
 */
#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>

typedef struct {
  int16_t fl;  // Front-Left
  int16_t fr;  // Front-Right
  int16_t rl;  // Rear-Left
  int16_t rr;  // Rear-Right
} MotorOutputs;

// ESC初期化（アームシーケンス含む）
void motorsInit();

// モーター出力書き込み
void motorsWrite(MotorOutputs *m);

// 出力値をMOTOR_MIN〜MOTOR_MAXにクランプ
void motorsConstrain(MotorOutputs *m);

#endif // MOTORS_H
