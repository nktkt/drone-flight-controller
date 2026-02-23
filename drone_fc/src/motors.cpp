/*
 * motors.cpp - ESCモーター制御
 *
 * Servoライブラリを使用してESCにPWM信号を送信
 * パルス幅: 1000μs (停止) 〜 2000μs (全開)
 */

#include "motors.h"
#include "config.h"
#include <Servo.h>

static Servo escFL;
static Servo escFR;
static Servo escRL;
static Servo escRR;

void motorsInit() {
  // ESCピンにアタッチ
  escFL.attach(MOTOR_FL_PIN, MOTOR_MIN, MOTOR_MAX);
  escFR.attach(MOTOR_FR_PIN, MOTOR_MIN, MOTOR_MAX);
  escRL.attach(MOTOR_RL_PIN, MOTOR_MIN, MOTOR_MAX);
  escRR.attach(MOTOR_RR_PIN, MOTOR_MIN, MOTOR_MAX);

  // 最小スロットルを送信してESCをアーム
  escFL.writeMicroseconds(MOTOR_ARM);
  escFR.writeMicroseconds(MOTOR_ARM);
  escRL.writeMicroseconds(MOTOR_ARM);
  escRR.writeMicroseconds(MOTOR_ARM);

  // ESCの初期化ビープを待つ
  delay(2000);
}

void motorsWrite(MotorOutputs *m) {
  escFL.writeMicroseconds(m->fl);
  escFR.writeMicroseconds(m->fr);
  escRL.writeMicroseconds(m->rl);
  escRR.writeMicroseconds(m->rr);
}

void motorsConstrain(MotorOutputs *m) {
  m->fl = constrain(m->fl, MOTOR_MIN, MOTOR_MAX);
  m->fr = constrain(m->fr, MOTOR_MIN, MOTOR_MAX);
  m->rl = constrain(m->rl, MOTOR_MIN, MOTOR_MAX);
  m->rr = constrain(m->rr, MOTOR_MIN, MOTOR_MAX);
}
