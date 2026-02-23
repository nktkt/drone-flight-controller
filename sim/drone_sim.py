#!/usr/bin/env python3
"""
Drone Flight Controller - PID性能シミュレーション

物理モデル:
  - 簡易剛体ドローン（Roll/Pitch/Yaw 3軸）
  - モーター応答遅れ（1次遅れフィルタ）
  - センサノイズ（ガウスノイズ）
  - 外乱（風、重心オフセット）

テストシナリオ:
  1. 静止ホバリング安定性
  2. 初期傾斜 15° からの復帰
  3. ステップ外乱応答
  4. 連続ランダム外乱
"""

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from dataclasses import dataclass, field
import os

# ============================================================
#  PIDパラメータ (config.h と同一)
# ============================================================

PID_ROLL_KP  = 5.0
PID_ROLL_KI  = 3.0     # [/s]
PID_ROLL_KD  = 12.0

PID_PITCH_KP = 5.0
PID_PITCH_KI = 3.0
PID_PITCH_KD = 12.0

PID_YAW_KP   = 4.0
PID_YAW_KI   = 2.0
PID_YAW_KD   = 0.0

PID_OUTPUT_MAX = 400
PID_ITERM_MAX  = 100.0
PID_IGATE_DEG  = 10.0   # I項ゲーティング閾値 [deg]

THROTTLE_HOVER = 1400
MOTOR_MIN = 1000
MOTOR_MAX = 2000

LOOP_HZ = 250
DT = 1.0 / LOOP_HZ

COMPLEMENTARY_ALPHA = 0.996

# ============================================================
#  物理モデルパラメータ
# ============================================================

MASS         = 0.5       # [kg] ドローン質量
ARM_LENGTH   = 0.125     # [m]  モーター中心距離 (250mmフレーム)
GRAVITY      = 9.81      # [m/s²]

# 慣性モーメント（小型ドローン概算）
IXX = 0.005   # [kg·m²] Roll
IYY = 0.005   # [kg·m²] Pitch
IZZ = 0.009   # [kg·m²] Yaw

# モーター推力係数: thrust[N] = KT * (PWM - 1000)
# THROTTLE_HOVER=1400のとき4モーターでちょうどホバリング:
#   4 * KT * (1400-1000) = MASS * GRAVITY
#   KT = 0.5 * 9.81 / (4 * 400) = 0.003066
KT = MASS * GRAVITY / (4.0 * (THROTTLE_HOVER - MOTOR_MIN))  # [N/μs]

# モーターのトルク/推力比
KM = 0.02  # [m] トルク/推力比（yaw用）

# モーター応答遅れ時定数
MOTOR_TAU = 0.02  # [s] 20ms (1次遅れ)

# センサノイズ
GYRO_NOISE_STD  = 0.5   # [°/s]
ACCEL_NOISE_STD = 0.3   # [°] 角度換算

# 空気抵抗係数（角速度への減衰）
DRAG_COEFF = 0.01  # [N·m·s/rad]


# ============================================================
#  PIDコントローラ (pid.cpp 完全再現)
# ============================================================

@dataclass
class PIDController:
    kp: float
    ki: float
    kd: float
    max_output: float
    integral: float = 0.0
    prev_error: float = 0.0

    def compute(self, setpoint: float, angle: float, gyro_rate: float, dt: float) -> float:
        error = setpoint - angle

        # P項
        p_term = self.kp * error

        # I項 (dt考慮、ワインドアップ防止 + error gating)
        if abs(error) < PID_IGATE_DEG:
            self.integral += self.ki * error * dt
        self.integral = np.clip(self.integral, -PID_ITERM_MAX, PID_ITERM_MAX)
        i_term = self.integral

        # D項 (ジャイロ角速度直接使用 = 微分キック回避)
        d_term = self.kd * gyro_rate

        # PID出力
        output = p_term + i_term - d_term
        return np.clip(output, -self.max_output, self.max_output)

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0


# ============================================================
#  ドローン物理モデル
# ============================================================

@dataclass
class DroneState:
    # 角度 [deg]
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    # 角速度 [deg/s]
    roll_rate: float = 0.0
    pitch_rate: float = 0.0
    yaw_rate: float = 0.0
    # 高度 [m]
    altitude: float = 1.0
    altitude_rate: float = 0.0
    # 実モーター出力 [μs] (応答遅れ後)
    motor_fl: float = THROTTLE_HOVER
    motor_fr: float = THROTTLE_HOVER
    motor_rl: float = THROTTLE_HOVER
    motor_rr: float = THROTTLE_HOVER


class DronePhysics:
    """簡易6DOF物理シミュレーション（3軸回転 + 高度）"""

    def __init__(self):
        self.state = DroneState()
        self.rng = np.random.default_rng(42)

    def update(self, cmd_fl: int, cmd_fr: int, cmd_rl: int, cmd_rr: int,
               disturbance_torque: np.ndarray = None, dt: float = DT):
        s = self.state

        # --- モーター応答遅れ (1次遅れフィルタ) ---
        alpha_m = dt / (MOTOR_TAU + dt)
        s.motor_fl += alpha_m * (cmd_fl - s.motor_fl)
        s.motor_fr += alpha_m * (cmd_fr - s.motor_fr)
        s.motor_rl += alpha_m * (cmd_rl - s.motor_rl)
        s.motor_rr += alpha_m * (cmd_rr - s.motor_rr)

        # --- モーター推力 [N] ---
        f_fl = KT * max(s.motor_fl - MOTOR_MIN, 0)
        f_fr = KT * max(s.motor_fr - MOTOR_MIN, 0)
        f_rl = KT * max(s.motor_rl - MOTOR_MIN, 0)
        f_rr = KT * max(s.motor_rr - MOTOR_MIN, 0)

        total_thrust = f_fl + f_fr + f_rl + f_rr

        # --- トルク計算 [N·m] ---
        # X配置:
        #   FL(CCW)  FR(CW)     Roll+  = 右傾斜: LEFT - RIGHT
        #       \  /             Pitch+ = 機首上げ: FRONT - REAR
        #        +               Yaw+   = 右旋回(CW): CCW反力 - CW反力
        #       /  \
        #   RL(CW)  RR(CCW)
        torque_roll  = ARM_LENGTH * ((f_fl + f_rl) - (f_fr + f_rr))  # LEFT - RIGHT
        torque_pitch = ARM_LENGTH * ((f_fl + f_fr) - (f_rl + f_rr))  # FRONT - REAR
        torque_yaw   = KM * ((f_fl + f_rr) - (f_fr + f_rl))          # CCW - CW

        # --- 外乱トルク ---
        if disturbance_torque is not None:
            torque_roll  += disturbance_torque[0]
            torque_pitch += disturbance_torque[1]
            torque_yaw   += disturbance_torque[2]

        # --- 空気抵抗 ---
        drag_roll  = -DRAG_COEFF * np.radians(s.roll_rate)
        drag_pitch = -DRAG_COEFF * np.radians(s.pitch_rate)
        drag_yaw   = -DRAG_COEFF * np.radians(s.yaw_rate)

        # --- 角加速度 [deg/s²] ---
        roll_accel  = np.degrees((torque_roll  + drag_roll)  / IXX)
        pitch_accel = np.degrees((torque_pitch + drag_pitch) / IYY)
        yaw_accel   = np.degrees((torque_yaw   + drag_yaw)  / IZZ)

        # --- 積分 (セミインプリシットオイラー) ---
        s.roll_rate  += roll_accel  * dt
        s.pitch_rate += pitch_accel * dt
        s.yaw_rate   += yaw_accel   * dt

        s.roll  += s.roll_rate  * dt
        s.pitch += s.pitch_rate * dt
        s.yaw   += s.yaw_rate   * dt

        # Yaw正規化
        if s.yaw > 180:   s.yaw -= 360
        if s.yaw < -180:  s.yaw += 360

        # --- 高度 ---
        roll_rad  = np.radians(s.roll)
        pitch_rad = np.radians(s.pitch)
        vertical_thrust = total_thrust * np.cos(roll_rad) * np.cos(pitch_rad)
        alt_accel = (vertical_thrust / MASS) - GRAVITY
        s.altitude_rate += alt_accel * dt
        s.altitude += s.altitude_rate * dt

    def get_sensor_data(self):
        """センサノイズ付きデータを返す"""
        s = self.state
        gyro_roll  = s.roll_rate  + self.rng.normal(0, GYRO_NOISE_STD)
        gyro_pitch = s.pitch_rate + self.rng.normal(0, GYRO_NOISE_STD)
        gyro_yaw   = s.yaw_rate   + self.rng.normal(0, GYRO_NOISE_STD)
        accel_roll  = s.roll  + self.rng.normal(0, ACCEL_NOISE_STD)
        accel_pitch = s.pitch + self.rng.normal(0, ACCEL_NOISE_STD)
        return gyro_roll, gyro_pitch, gyro_yaw, accel_roll, accel_pitch


# ============================================================
#  相補フィルタ (imu.cpp 再現)
# ============================================================

class ComplementaryFilter:
    def __init__(self):
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0

    def update(self, gyro_roll, gyro_pitch, gyro_yaw, accel_roll, accel_pitch, dt):
        self.roll  = COMPLEMENTARY_ALPHA * (self.roll  + gyro_roll  * dt) \
                   + (1.0 - COMPLEMENTARY_ALPHA) * accel_roll
        self.pitch = COMPLEMENTARY_ALPHA * (self.pitch + gyro_pitch * dt) \
                   + (1.0 - COMPLEMENTARY_ALPHA) * accel_pitch
        self.yaw  += gyro_yaw * dt
        if self.yaw >  180: self.yaw -= 360
        if self.yaw < -180: self.yaw += 360
        return self.roll, self.pitch, self.yaw


# ============================================================
#  シミュレーション実行
# ============================================================

def run_simulation(scenario_name: str, duration: float,
                   initial_state: dict = None,
                   disturbance_fn=None):
    """
    シミュレーション実行

    Args:
        scenario_name: シナリオ名
        duration: シミュレーション時間 [s]
        initial_state: 初期状態 dict
        disturbance_fn: fn(t) -> np.array([torque_roll, torque_pitch, torque_yaw])
    """
    steps = int(duration / DT)

    # 初期化
    drone = DronePhysics()
    if initial_state:
        for k, v in initial_state.items():
            setattr(drone.state, k, v)

    cf = ComplementaryFilter()
    if initial_state:
        cf.roll  = initial_state.get("roll", 0.0)
        cf.pitch = initial_state.get("pitch", 0.0)
        cf.yaw   = initial_state.get("yaw", 0.0)

    pid_roll  = PIDController(PID_ROLL_KP,  PID_ROLL_KI,  PID_ROLL_KD,  PID_OUTPUT_MAX)
    pid_pitch = PIDController(PID_PITCH_KP, PID_PITCH_KI, PID_PITCH_KD, PID_OUTPUT_MAX)
    pid_yaw   = PIDController(PID_YAW_KP,   PID_YAW_KI,   PID_YAW_KD,  PID_OUTPUT_MAX)

    # ログ
    log = {
        "time": np.zeros(steps),
        "true_roll": np.zeros(steps),   "true_pitch": np.zeros(steps),  "true_yaw": np.zeros(steps),
        "est_roll": np.zeros(steps),    "est_pitch": np.zeros(steps),   "est_yaw": np.zeros(steps),
        "motor_fl": np.zeros(steps),    "motor_fr": np.zeros(steps),
        "motor_rl": np.zeros(steps),    "motor_rr": np.zeros(steps),
        "pid_roll": np.zeros(steps),    "pid_pitch": np.zeros(steps),   "pid_yaw": np.zeros(steps),
        "altitude": np.zeros(steps),
        "gyro_roll": np.zeros(steps),   "gyro_pitch": np.zeros(steps),
        "disturbance": np.zeros((steps, 3)),
    }

    for i in range(steps):
        t = i * DT
        log["time"][i] = t

        # --- センサ読み取り ---
        gyro_r, gyro_p, gyro_y, acc_r, acc_p = drone.get_sensor_data()

        # --- 相補フィルタ ---
        est_r, est_p, est_y = cf.update(gyro_r, gyro_p, gyro_y, acc_r, acc_p, DT)

        # --- PID ---
        pid_out_r = pid_roll.compute(0.0,  est_r, gyro_r, DT)
        pid_out_p = pid_pitch.compute(0.0, est_p, gyro_p, DT)
        pid_out_y = pid_yaw.compute(0.0,   est_y, gyro_y, DT)

        # --- モーターミキシング (X配置) ---
        cmd_fl = int(THROTTLE_HOVER + pid_out_r + pid_out_p + pid_out_y)  # 左前 CCW
        cmd_fr = int(THROTTLE_HOVER - pid_out_r + pid_out_p - pid_out_y)  # 右前 CW
        cmd_rl = int(THROTTLE_HOVER + pid_out_r - pid_out_p - pid_out_y)  # 左後 CW
        cmd_rr = int(THROTTLE_HOVER - pid_out_r - pid_out_p + pid_out_y)  # 右後 CCW

        cmd_fl = max(MOTOR_MIN, min(MOTOR_MAX, cmd_fl))
        cmd_fr = max(MOTOR_MIN, min(MOTOR_MAX, cmd_fr))
        cmd_rl = max(MOTOR_MIN, min(MOTOR_MAX, cmd_rl))
        cmd_rr = max(MOTOR_MIN, min(MOTOR_MAX, cmd_rr))

        # --- 外乱 ---
        dist = disturbance_fn(t) if disturbance_fn else np.zeros(3)

        # --- 物理更新 ---
        drone.update(cmd_fl, cmd_fr, cmd_rl, cmd_rr, dist, DT)

        # --- ログ記録 ---
        log["true_roll"][i]  = drone.state.roll
        log["true_pitch"][i] = drone.state.pitch
        log["true_yaw"][i]   = drone.state.yaw
        log["est_roll"][i]   = est_r
        log["est_pitch"][i]  = est_p
        log["est_yaw"][i]    = est_y
        log["motor_fl"][i]   = cmd_fl
        log["motor_fr"][i]   = cmd_fr
        log["motor_rl"][i]   = cmd_rl
        log["motor_rr"][i]   = cmd_rr
        log["pid_roll"][i]   = pid_out_r
        log["pid_pitch"][i]  = pid_out_p
        log["pid_yaw"][i]    = pid_out_y
        log["altitude"][i]   = drone.state.altitude
        log["gyro_roll"][i]  = gyro_r
        log["gyro_pitch"][i] = gyro_p
        log["disturbance"][i] = dist

    return log


# ============================================================
#  シナリオ定義
# ============================================================

def scenario_hover():
    """シナリオ1: 静止ホバリング安定性（初期完全水平）"""
    return run_simulation("hover", duration=5.0)

def scenario_initial_tilt():
    """シナリオ2: 初期傾斜 15°/10° からの復帰"""
    return run_simulation("initial_tilt", duration=5.0,
                          initial_state={"roll": 15.0, "pitch": 10.0, "yaw": 5.0})

def scenario_step_disturbance():
    """シナリオ3: t=1.0sでステップ外乱 0.03 N·m"""
    def dist_fn(t):
        if 1.0 <= t < 1.5:
            return np.array([0.03, 0.02, 0.01])
        return np.zeros(3)
    return run_simulation("step_disturbance", duration=5.0,
                          disturbance_fn=dist_fn)

def scenario_random_wind():
    """シナリオ4: 連続ランダム外乱（風の乱流モデル）"""
    rng = np.random.default_rng(123)
    # 事前に外乱を生成（時間相関付き）
    steps = int(10.0 / DT)
    wind = np.zeros((steps, 3))
    for i in range(1, steps):
        # ランダムウォーク + 減衰 (OU過程)
        wind[i] = wind[i-1] * 0.995 + rng.normal(0, 0.005, 3)

    def dist_fn(t):
        idx = int(t / DT)
        if idx < len(wind):
            return wind[idx]
        return np.zeros(3)

    return run_simulation("random_wind", duration=10.0,
                          disturbance_fn=dist_fn)


# ============================================================
#  可視化
# ============================================================

def plot_results(logs: dict, output_dir: str):
    """全シナリオの結果をプロット"""
    os.makedirs(output_dir, exist_ok=True)

    for name, log in logs.items():
        fig, axes = plt.subplots(4, 1, figsize=(14, 16), sharex=True)
        fig.suptitle(f"Drone PID Simulation: {name}", fontsize=16, fontweight="bold")

        t = log["time"]

        # --- 姿勢角度 ---
        ax = axes[0]
        ax.plot(t, log["true_roll"],  "r-",  alpha=0.7, label="True Roll")
        ax.plot(t, log["true_pitch"], "b-",  alpha=0.7, label="True Pitch")
        ax.plot(t, log["true_yaw"],   "g-",  alpha=0.7, label="True Yaw")
        ax.plot(t, log["est_roll"],   "r--", alpha=0.5, linewidth=0.8, label="Est Roll")
        ax.plot(t, log["est_pitch"],  "b--", alpha=0.5, linewidth=0.8, label="Est Pitch")
        ax.axhline(y=0, color="k", linewidth=0.5, linestyle=":")
        ax.set_ylabel("Angle [deg]")
        ax.set_title("Attitude Angles (True vs Estimated)")
        ax.legend(loc="upper right", fontsize=8)
        ax.grid(True, alpha=0.3)

        # --- PID出力 ---
        ax = axes[1]
        ax.plot(t, log["pid_roll"],  "r-", alpha=0.7, label="PID Roll")
        ax.plot(t, log["pid_pitch"], "b-", alpha=0.7, label="PID Pitch")
        ax.plot(t, log["pid_yaw"],   "g-", alpha=0.7, label="PID Yaw")
        ax.axhline(y= PID_OUTPUT_MAX, color="k", linewidth=0.5, linestyle="--", alpha=0.3)
        ax.axhline(y=-PID_OUTPUT_MAX, color="k", linewidth=0.5, linestyle="--", alpha=0.3)
        ax.set_ylabel("PID Output")
        ax.set_title("PID Controller Output")
        ax.legend(loc="upper right", fontsize=8)
        ax.grid(True, alpha=0.3)

        # --- モーター出力 ---
        ax = axes[2]
        ax.plot(t, log["motor_fl"], label="FL (CCW)", alpha=0.7)
        ax.plot(t, log["motor_fr"], label="FR (CW)",  alpha=0.7)
        ax.plot(t, log["motor_rl"], label="RL (CW)",  alpha=0.7)
        ax.plot(t, log["motor_rr"], label="RR (CCW)", alpha=0.7)
        ax.axhline(y=THROTTLE_HOVER, color="k", linewidth=0.5, linestyle=":", label="Hover")
        ax.set_ylabel("Motor PWM [us]")
        ax.set_title("Motor Outputs")
        ax.legend(loc="upper right", fontsize=8)
        ax.grid(True, alpha=0.3)
        ax.set_ylim(MOTOR_MIN - 50, MOTOR_MAX + 50)

        # --- 高度 ---
        ax = axes[3]
        ax.plot(t, log["altitude"], "k-", linewidth=1.5, label="Altitude")
        ax.axhline(y=1.0, color="gray", linewidth=0.5, linestyle=":")
        ax.set_ylabel("Altitude [m]")
        ax.set_xlabel("Time [s]")
        ax.set_title("Altitude")
        ax.legend(loc="upper right", fontsize=8)
        ax.grid(True, alpha=0.3)

        plt.tight_layout()
        filepath = os.path.join(output_dir, f"sim_{name}.png")
        fig.savefig(filepath, dpi=150)
        plt.close(fig)
        print(f"  Saved: {filepath}")


def print_performance_metrics(logs: dict):
    """性能指標を算出・表示"""
    print("\n" + "=" * 78)
    print("  PERFORMANCE METRICS")
    print("=" * 78)

    for name, log in logs.items():
        t = log["time"]
        # 定常状態: 最後の50%を使用
        n = len(t)
        ss_start = n // 2
        ss_roll  = log["true_roll"][ss_start:]
        ss_pitch = log["true_pitch"][ss_start:]
        ss_yaw   = log["true_yaw"][ss_start:]
        ss_alt   = log["altitude"][ss_start:]

        # 最大偏差
        max_roll  = np.max(np.abs(log["true_roll"]))
        max_pitch = np.max(np.abs(log["true_pitch"]))

        # 定常偏差 (RMS)
        rms_roll  = np.sqrt(np.mean(ss_roll**2))
        rms_pitch = np.sqrt(np.mean(ss_pitch**2))
        rms_yaw   = np.sqrt(np.mean(ss_yaw**2))

        # 整定時間 (±2°以内)
        settle_roll  = find_settling_time(t, log["true_roll"],  threshold=2.0)
        settle_pitch = find_settling_time(t, log["true_pitch"], threshold=2.0)

        # 高度変動
        alt_variation = np.max(ss_alt) - np.min(ss_alt)

        # モーター飽和率
        motors = np.column_stack([log["motor_fl"], log["motor_fr"],
                                  log["motor_rl"], log["motor_rr"]])
        saturation = np.mean((motors <= MOTOR_MIN + 10) | (motors >= MOTOR_MAX - 10)) * 100

        print(f"\n  --- {name} ---")
        print(f"  Max Roll deviation:     {max_roll:7.2f} deg")
        print(f"  Max Pitch deviation:    {max_pitch:7.2f} deg")
        print(f"  Steady-state RMS Roll:  {rms_roll:7.3f} deg")
        print(f"  Steady-state RMS Pitch: {rms_pitch:7.3f} deg")
        print(f"  Steady-state RMS Yaw:   {rms_yaw:7.3f} deg")
        print(f"  Settling time Roll:     {settle_roll:7.3f} s    (to +/-2 deg)")
        print(f"  Settling time Pitch:    {settle_pitch:7.3f} s    (to +/-2 deg)")
        print(f"  Altitude variation:     {alt_variation:7.3f} m   (steady-state)")
        print(f"  Motor saturation:       {saturation:7.1f} %")

        # 判定
        stable = rms_roll < 1.0 and rms_pitch < 1.0
        fast   = settle_roll < 0.5 and settle_pitch < 0.5
        indoor = max_roll < 20.0 and max_pitch < 20.0

        status = "PASS" if (stable and indoor) else "FAIL"
        print(f"  Hover stability:        {status}")
        if stable and fast and indoor:
            print(f"  Rating:                 EXCELLENT")
        elif stable and indoor:
            print(f"  Rating:                 GOOD")
        elif indoor:
            print(f"  Rating:                 MARGINAL")
        else:
            print(f"  Rating:                 UNSTABLE")


def find_settling_time(t, signal, threshold=2.0):
    """信号が閾値内に収まった最初の時刻を返す"""
    n = len(signal)
    for i in range(n - 1, -1, -1):
        if abs(signal[i]) > threshold:
            if i < n - 1:
                return t[min(i + 1, n - 1)]
            return t[-1]
    return 0.0


# ============================================================
#  メイン
# ============================================================

def main():
    print("=" * 78)
    print("  DRONE FLIGHT CONTROLLER - PID PERFORMANCE SIMULATION")
    print("  Physics: Rigid body 3-axis + altitude")
    print("  Controller: PID (MultiWii-style) + Complementary filter")
    print(f"  Loop rate: {LOOP_HZ} Hz  |  dt = {DT*1000:.1f} ms")
    print("=" * 78)

    output_dir = os.path.join(os.path.dirname(__file__), "..", "docs", "sim_results")

    print("\n[1/4] Running: Static hover...")
    log_hover = scenario_hover()

    print("[2/4] Running: Initial tilt recovery (15 deg)...")
    log_tilt = scenario_initial_tilt()

    print("[3/4] Running: Step disturbance response...")
    log_step = scenario_step_disturbance()

    print("[4/4] Running: Continuous random wind...")
    log_wind = scenario_random_wind()

    logs = {
        "1_static_hover": log_hover,
        "2_tilt_recovery": log_tilt,
        "3_step_disturbance": log_step,
        "4_random_wind": log_wind,
    }

    print("\nGenerating plots...")
    plot_results(logs, output_dir)

    print_performance_metrics(logs)

    print("\n" + "=" * 78)
    print("  SIMULATION COMPLETE")
    print(f"  Graphs saved to: {output_dir}/")
    print("=" * 78)


if __name__ == "__main__":
    main()
