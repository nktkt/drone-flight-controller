/*
 * Drone Flight Controller - MultiWii Style
 * Arduino Pro Mini 5V/16MHz + MPU6050 + 4x ESC + HC-05 Bluetooth
 *
 * PID安定化ホバリング制御
 * シミュレーション・デバッグ対応
 */

#include <Wire.h>
#include <Servo.h>
#include <SoftwareSerial.h>
#include "src/config.h"
#include "src/imu.h"
#include "src/pid.h"
#include "src/motors.h"
#include "src/bluetooth_debug.h"

// ============================================================
//  グローバル変数
// ============================================================

// IMUデータ
float angleRoll  = 0.0f;
float anglePitch = 0.0f;
float angleYaw   = 0.0f;
float gyroRoll   = 0.0f;
float gyroPitch  = 0.0f;
float gyroYaw    = 0.0f;

// PIDコントローラ
PIDController pidRoll;
PIDController pidPitch;
PIDController pidYaw;

// モーター出力
MotorOutputs motors;

// Bluetoothデバッグ
BluetoothDebug btDebug(BT_RX_PIN, BT_TX_PIN);

// ループタイミング
unsigned long loopTimer     = 0;
unsigned long lastDebugTime = 0;

// スロットル入力（シミュレーション用、固定値）
int16_t throttleInput = THROTTLE_HOVER;

// フライトステータス
bool armed = false;
bool simulationMode = true;

// ARM安全シーケンス: 'a' を2回連続で送信（1秒以内）
unsigned long armRequestTime = 0;
bool armPending = false;

// ============================================================
//  セットアップ
// ============================================================

void setup() {
  // ステータスLED
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

  // シリアル（USBデバッグ）
  Serial.begin(115200);
  Serial.println(F("=== Drone FC v1.0 ==="));
  Serial.println(F("Initializing..."));

  // Bluetoothデバッグ初期化
  btDebug.begin(BT_BAUD);

  // I2C初期化
  Wire.begin();
  Wire.setClock(400000);  // 400kHz Fast Mode

  // IMU初期化
  Serial.print(F("IMU init... "));
  if (imuInit()) {
    Serial.println(F("OK"));
  } else {
    Serial.println(F("FAILED!"));
    errorBlink();
  }

  // IMUキャリブレーション
  Serial.println(F("Calibrating gyro (keep still)..."));
  btDebug.send("CAL: Gyro calibrating...");
  imuCalibrate();
  Serial.println(F("Calibration done."));
  btDebug.send("CAL: Done");

  // PID初期化
  pidInit(&pidRoll,  PID_ROLL_KP,  PID_ROLL_KI,  PID_ROLL_KD,  PID_OUTPUT_MAX);
  pidInit(&pidPitch, PID_PITCH_KP, PID_PITCH_KI, PID_PITCH_KD, PID_OUTPUT_MAX);
  pidInit(&pidYaw,   PID_YAW_KP,   PID_YAW_KI,   PID_YAW_KD,   PID_OUTPUT_MAX);

  // モーター初期化（ESCアーム）
  Serial.print(F("ESC init... "));
  motorsInit();
  Serial.println(F("OK"));

  // シミュレーションモード通知
  Serial.println(F("** SIMULATION MODE **"));
  Serial.println(F("Send 'a' twice within 1s to arm, 'd' to disarm"));
  Serial.println(F("Send '+'/'-' to adjust throttle"));
  Serial.println(F("Send 's' for status dump"));
  btDebug.send("READY: Simulation mode");

  digitalWrite(LED_PIN, LOW);
  loopTimer = micros();
}

// ============================================================
//  メインループ (250Hz = 4000μs)
// ============================================================

void loop() {
  // --- IMU読み取り & 姿勢推定 ---
  imuUpdate();
  imuGetAngles(&angleRoll, &anglePitch, &angleYaw);
  imuGetGyro(&gyroRoll, &gyroPitch, &gyroYaw);

  // --- コマンド処理 ---
  processCommands();

  // --- PID演算 ---
  // 目標角度: 0° (水平ホバリング)
  const float dt = LOOP_PERIOD_US / 1000000.0f;
  float pidOutRoll  = pidCompute(&pidRoll,  0.0f, angleRoll,  gyroRoll,  dt);
  float pidOutPitch = pidCompute(&pidPitch, 0.0f, anglePitch, gyroPitch, dt);
  float pidOutYaw   = pidCompute(&pidYaw,   0.0f, angleYaw,   gyroYaw,   dt);

  // --- モーターミキシング (X配置) ---
  //   FL(CCW)  FR(CW)
  //       \  /
  //        +
  //       /  \
  //   RL(CW)  RR(CCW)
  if (armed) {
    motors.fl = throttleInput + pidOutRoll + pidOutPitch + pidOutYaw;  // 左前 CCW
    motors.fr = throttleInput - pidOutRoll + pidOutPitch - pidOutYaw;  // 右前 CW
    motors.rl = throttleInput + pidOutRoll - pidOutPitch - pidOutYaw;  // 左後 CW
    motors.rr = throttleInput - pidOutRoll - pidOutPitch + pidOutYaw;  // 右後 CCW
    motorsConstrain(&motors);
  } else {
    motors.fl = MOTOR_MIN;
    motors.fr = MOTOR_MIN;
    motors.rl = MOTOR_MIN;
    motors.rr = MOTOR_MIN;
  }

  // --- モーター出力 ---
  if (simulationMode) {
    // シミュレーション: 実際のESCには書き込まない
    // デバッグ出力のみ
  } else {
    motorsWrite(&motors);
  }

  // --- Bluetoothデバッグ送信 (10Hz) ---
  unsigned long now = millis();
  if (now - lastDebugTime >= DEBUG_INTERVAL_MS) {
    lastDebugTime = now;
    sendDebugData(pidOutRoll, pidOutPitch, pidOutYaw);
  }

  // --- LEDステータス ---
  updateStatusLED();

  // --- ループレート制御 (250Hz) ---
  while (micros() - loopTimer < LOOP_PERIOD_US);
  loopTimer += LOOP_PERIOD_US;
  // オーバーラン検出: 2周期以上遅延したらリセット
  if (micros() - loopTimer > LOOP_PERIOD_US) {
    loopTimer = micros();
  }
}

// ============================================================
//  コマンド処理
// ============================================================

void processCommands() {
  // USB Serial
  while (Serial.available()) {
    char c = Serial.read();
    handleCommand(c);
  }

  // Bluetooth
  char btCmd = btDebug.readCommand();
  if (btCmd != 0) {
    handleCommand(btCmd);
  }
}

void handleCommand(char cmd) {
  switch (cmd) {
    case 'a': case 'A':
      if (armPending && (millis() - armRequestTime < 1000)) {
        // 2回目の 'a' → ARM確定
        armed = true;
        armPending = false;
        pidReset(&pidRoll);
        pidReset(&pidPitch);
        pidReset(&pidYaw);
        Serial.println(F("** ARMED **"));
        btDebug.send("ARMED");
      } else {
        // 1回目の 'a' → ARM待機
        armPending = true;
        armRequestTime = millis();
        Serial.println(F("ARM requested - send 'a' again within 1s to confirm"));
        btDebug.send("ARM? Confirm with 'a'");
      }
      break;

    case 'd': case 'D':
      armed = false;
      armPending = false;
      throttleInput = THROTTLE_HOVER;
      Serial.println(F("** DISARMED **"));
      btDebug.send("DISARMED");
      break;

    case '+': case '=':
      throttleInput = constrain(throttleInput + 10, MOTOR_MIN, MOTOR_MAX);
      Serial.print(F("Throttle: ")); Serial.println(throttleInput);
      break;

    case '-': case '_':
      throttleInput = constrain(throttleInput - 10, MOTOR_MIN, MOTOR_MAX);
      Serial.print(F("Throttle: ")); Serial.println(throttleInput);
      break;

    case 's': case 'S':
      printFullStatus();
      break;

    case 'm': case 'M':
      if (armed) {
        Serial.println(F("ERROR: Disarm first to change mode"));
        break;
      }
      simulationMode = !simulationMode;
      Serial.print(F("Simulation: "));
      Serial.println(simulationMode ? F("ON") : F("OFF"));
      break;

    case 'p': case 'P':
      printPIDTuning();
      break;
  }
}

// ============================================================
//  デバッグ出力
// ============================================================

void sendDebugData(float pidR, float pidP, float pidY) {
  // USB Serial - コンパクトフォーマット
  Serial.print(F("R:"));   Serial.print(angleRoll, 1);
  Serial.print(F(" P:"));  Serial.print(anglePitch, 1);
  Serial.print(F(" Y:"));  Serial.print(angleYaw, 1);
  Serial.print(F(" M:"));
  Serial.print(motors.fl); Serial.print(',');
  Serial.print(motors.fr); Serial.print(',');
  Serial.print(motors.rl); Serial.print(',');
  Serial.println(motors.rr);

  // Bluetooth - JSONフォーマット (モバイルアプリ用)
  // AVRではsnprintfの%fが非対応のためdtostrf使用
  char sR[8], sP[8], sY[8];
  dtostrf(angleRoll,  4, 1, sR);
  dtostrf(anglePitch, 4, 1, sP);
  dtostrf(angleYaw,   4, 1, sY);
  char buf[128];
  snprintf(buf, sizeof(buf),
    "{\"r\":%s,\"p\":%s,\"y\":%s,\"m\":[%d,%d,%d,%d],\"t\":%d}",
    sR, sP, sY,
    motors.fl, motors.fr, motors.rl, motors.rr,
    throttleInput);
  btDebug.send(buf);
}

void printFullStatus() {
  Serial.println(F("\n--- STATUS ---"));
  Serial.print(F("Armed: "));     Serial.println(armed ? F("YES") : F("NO"));
  Serial.print(F("Sim Mode: "));  Serial.println(simulationMode ? F("ON") : F("OFF"));
  Serial.print(F("Throttle: "));  Serial.println(throttleInput);
  Serial.print(F("Roll:  "));     Serial.print(angleRoll, 2);  Serial.println(F("°"));
  Serial.print(F("Pitch: "));     Serial.print(anglePitch, 2); Serial.println(F("°"));
  Serial.print(F("Yaw:   "));     Serial.print(angleYaw, 2);   Serial.println(F("°"));
  Serial.print(F("Motors: "));
  Serial.print(motors.fl); Serial.print(F(" / "));
  Serial.print(motors.fr); Serial.print(F(" / "));
  Serial.print(motors.rl); Serial.print(F(" / "));
  Serial.println(motors.rr);
  Serial.println(F("--------------\n"));
}

void printPIDTuning() {
  Serial.println(F("\n--- PID TUNING ---"));
  Serial.print(F("Roll  Kp=")); Serial.print(pidRoll.kp, 3);
  Serial.print(F(" Ki=")); Serial.print(pidRoll.ki, 4);
  Serial.print(F(" Kd=")); Serial.println(pidRoll.kd, 2);
  Serial.print(F("Pitch Kp=")); Serial.print(pidPitch.kp, 3);
  Serial.print(F(" Ki=")); Serial.print(pidPitch.ki, 4);
  Serial.print(F(" Kd=")); Serial.println(pidPitch.kd, 2);
  Serial.print(F("Yaw   Kp=")); Serial.print(pidYaw.kp, 3);
  Serial.print(F(" Ki=")); Serial.print(pidYaw.ki, 4);
  Serial.print(F(" Kd=")); Serial.println(pidYaw.kd, 2);
  Serial.println(F("------------------\n"));
}

// ============================================================
//  ステータスLED
// ============================================================

void updateStatusLED() {
  static unsigned long lastBlink = 0;
  static bool ledState = false;
  unsigned long now = millis();

  uint16_t interval;
  if (!armed) {
    interval = 1000;  // 1Hz: ディスアーム
  } else if (simulationMode) {
    interval = 250;   // 4Hz: シミュレーション中
  } else {
    interval = 100;   // 10Hz: フライト中
  }

  if (now - lastBlink >= interval) {
    lastBlink = now;
    ledState = !ledState;
    digitalWrite(LED_PIN, ledState);
  }
}

// ============================================================
//  エラー処理
// ============================================================

void errorBlink() {
  while (true) {
    digitalWrite(LED_PIN, HIGH);
    delay(100);
    digitalWrite(LED_PIN, LOW);
    delay(100);
  }
}
