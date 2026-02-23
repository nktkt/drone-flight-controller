/*
 * config.h - 設定定数
 */
#ifndef CONFIG_H
#define CONFIG_H

// ============================================================
//  ピンアサイン
// ============================================================

// ESC PWM出力ピン (X配置)
#define MOTOR_FL_PIN    3   // Front-Left  (CCW)
#define MOTOR_FR_PIN    5   // Front-Right (CW)
#define MOTOR_RL_PIN    6   // Rear-Left   (CW)
#define MOTOR_RR_PIN    9   // Rear-Right  (CCW)

// MPU6050
#define MPU_INT_PIN     2   // INT0

// Bluetooth HC-05 (SoftwareSerial)
#define BT_RX_PIN       10  // Arduino RX ← HC-05 TX
#define BT_TX_PIN       11  // Arduino TX → HC-05 RX (via divider)
#define BT_BAUD         9600

// Status LED
#define LED_PIN         13

// ============================================================
//  PIDゲイン (MultiWii風チューニング)
// ============================================================

// Roll PID (D/P比 ≈ 2.0)
#define PID_ROLL_KP     5.0f
#define PID_ROLL_KI     3.0f    // [/s] (dt考慮済み)
#define PID_ROLL_KD     12.0f

// Pitch PID
#define PID_PITCH_KP    5.0f
#define PID_PITCH_KI    3.0f    // [/s] (dt考慮済み)
#define PID_PITCH_KD    12.0f

// Yaw PID
#define PID_YAW_KP      4.0f
#define PID_YAW_KI      2.0f    // [/s] (dt考慮済み)
#define PID_YAW_KD      0.0f

// PID出力リミット
#define PID_OUTPUT_MAX   400

// PID積分リミット（ワインドアップ防止）
#define PID_ITERM_MAX    100.0f

// I項ゲーティング閾値 (この角度以下でのみI項蓄積)
#define PID_IGATE_DEG    10.0f

// ============================================================
//  モーター設定
// ============================================================

#define MOTOR_MIN       1000   // ESC最小パルス幅 (μs)
#define MOTOR_MAX       2000   // ESC最大パルス幅 (μs)
#define MOTOR_ARM       1000   // アーム時のパルス幅

// ホバリングスロットル目安
#define THROTTLE_HOVER  1400

// ============================================================
//  ループ制御
// ============================================================

#define LOOP_RATE_HZ    250
#define LOOP_PERIOD_US  (1000000UL / LOOP_RATE_HZ)  // 4000μs

// デバッグ出力間隔
#define DEBUG_INTERVAL_MS  100  // 10Hz

// ============================================================
//  IMU設定
// ============================================================

// 相補フィルタ係数 (0.0~1.0, 高いほどジャイロ重視)
#define COMPLEMENTARY_ALPHA  0.996f

// ジャイロキャリブレーション サンプル数
#define GYRO_CAL_SAMPLES     2000

// MPU6050 I2Cアドレス (AD0=GND)
#define MPU_ADDR             0x68

// ジャイロ感度 (±500°/s → 65.5 LSB/°/s)
#define GYRO_SENSITIVITY     65.5f

// 加速度計感度 (±8g → 4096 LSB/g)
#define ACCEL_SENSITIVITY    4096.0f

#endif // CONFIG_H
