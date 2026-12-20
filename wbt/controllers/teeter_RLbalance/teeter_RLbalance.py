import math
import os
import re
import random
from pathlib import Path
from controller import Robot


# Physical robot parameters (matches teeter_web.ino & rl/env.py)
WHEEL_RADIUS = 0.0325
MOTOR_NOLOAD_SPEED = 21.0
MOTOR_STALL_TORQUE = 0.08
MOTOR_LAG = 0.015

# Firmware / RL policy constants (mirrors firmware/teeter_web/teeter_web.ino & rl/env.py)
FILTER_TAU = 0.5
ACC_GATE_G = 0.25
V_EST_TAU = 0.08
P_W_MODEL = 21.0
P_PERIOD_S = 0.010            # 100 Hz policy inference (DECIM=4 at 400 Hz in firmware)
P_STACK = 3
P_SCALE = (1.0, 1.0 / 5.0, 1.0 / 0.5, 1.0 / 0.25, 1.0 / 0.3, 1.0)
DRIVE_ACC = 0.30
DRIVE_MAX = 0.40
ARM_DEG = 5.0
FALL_DEG = 22.0
ARM_MS = 500
TRIM_DEG = 0.0
POSITION_LIMIT = 0.50

POLICY_HEADER = (
    Path(__file__).resolve().parents[3] / "firmware" / "teeter_web" / "policy.h"
)

# Realistic plant/sensor nonideality parameters (same model as teeter.wbt setup)
NOISE_SEED = int(os.environ.get("TEETER_SEED", "42"))
ACCEL_NOISE_STD = 0.08        # m/s^2 RMS per axis
GYRO_NOISE_STD = 0.006        # rad/s RMS per axis (~0.34 deg/s)
GYRO_BIAS = 0.008             # rad/s static pitch bias (~0.46 deg/s)
GYRO_DRIFT_STD = 0.0003       # rad/s/sqrt(s) bias random walk
GYRO_DRIFT_LIMIT = 0.012      # rad/s max drift magnitude (~0.69 deg/s)

MOTOR_DEADZONE_FWD = 0.05     # fraction of full drive command (forward breakaway)
MOTOR_DEADZONE_REV = 0.06     # fraction of full drive command (reverse breakaway)
TORQUE_RIPPLE_FRAC = 0.12     # +/-12% multiplicative ripple on electromagnetic torque
COGGING_TORQUE = 0.0012       # N*m magnetic cogging torque amplitude

BACKLASH_DEG = 3.5            # total gearbox output-shaft slop (deg)
BACKLASH_HALF = math.radians(BACKLASH_DEG * 0.5)
ROTOR_INERTIA = 4.0e-6        # kg*m^2 reflected rotor + gear-train inertia
ROTOR_DAMPING = 2.0e-4        # N*m*s/rad rotor viscous loss
GEAR_STIFFNESS = 2.5          # N*m/rad plastic gear-tooth contact stiffness
GEAR_DAMPING = 0.0045         # N*m*s/rad tooth contact damping
BACKLASH_SUBSTEPS = 20

VIB_FREQ_HZ = 28.0            # Hz motor/gearbox buzz frequency
VIB_ACCEL_AMP = 0.06          # m/s^2 accel buzz amplitude at rated load/speed
VIB_GYRO_AMP = 0.004          # rad/s gyro buzz amplitude at rated load/speed
FLEX_FREQ_HZ = 16.0           # Hz snap-fit chassis flex mode
FLEX_ZETA = 0.12              # damping ratio of chassis flex mode
FLEX_IMPACT_GAIN = 35.0       # rad/s^2 per N*m torque step
FLEX_ACCEL_ARM = 0.118        # m height of IMU above axle


def _flag(name, default=True):
    val = os.environ.get(name)
    if val is None:
        return default
    return val.strip().lower() not in ("0", "false", "no", "off")


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def apply_motor_deadzone(voltage):
    if voltage > MOTOR_DEADZONE_FWD:
        return voltage - MOTOR_DEADZONE_FWD
    if voltage < -MOTOR_DEADZONE_REV:
        return voltage + MOTOR_DEADZONE_REV
    return 0.0


def _parse_c_float_array(text, name):
    m = re.search(
        rf"static\s+const\s+float\s+{re.escape(name)}\s*(?:\[[^\]]*\]\s*)+\=\s*\{{([^}}]+)\}}\s*;",
        text,
        flags=re.DOTALL,
    )
    if not m:
        raise ValueError(f"Array {name} not found in {POLICY_HEADER}")
    raw = m.group(1)
    vals = [float(tok.rstrip("fF")) for tok in re.split(r"[\s,]+", raw.strip()) if tok]
    return vals


def load_policy(header_path=POLICY_HEADER):
    text = Path(header_path).read_text(encoding="utf-8")
    if "POLICY_POLICY_PLACEHOLDER" in text:
        raise RuntimeError(
            f"{header_path} is a placeholder policy. Run rl/export_policy.py first."
        )
    m_obs = re.search(r"#define\s+POLICY_OBS\s+(\d+)", text)
    m_hid = re.search(r"#define\s+POLICY_HID\s+(\d+)", text)
    if not m_obs or not m_hid:
        raise ValueError(f"POLICY_OBS/POLICY_HID defines missing in {header_path}")
    obs_dim = int(m_obs.group(1))
    hid_dim = int(m_hid.group(1))

    w0_flat = _parse_c_float_array(text, "POLICY_W0")
    b0 = _parse_c_float_array(text, "POLICY_B0")
    w1_flat = _parse_c_float_array(text, "POLICY_W1")
    b1 = _parse_c_float_array(text, "POLICY_B1")
    w2_flat = _parse_c_float_array(text, "POLICY_W2")
    b2 = _parse_c_float_array(text, "POLICY_B2")

    assert len(w0_flat) == hid_dim * obs_dim
    assert len(b0) == hid_dim
    assert len(w1_flat) == hid_dim * hid_dim
    assert len(b1) == hid_dim
    assert len(w2_flat) == hid_dim
    assert len(b2) == 1

    w0 = [w0_flat[j * obs_dim : (j + 1) * obs_dim] for j in range(hid_dim)]
    w1 = [w1_flat[j * hid_dim : (j + 1) * hid_dim] for j in range(hid_dim)]
    return obs_dim, hid_dim, w0, b0, w1, b1, w2_flat, b2[0]


def policy_forward(policy, obs):
    """Exact mirror of teeter_web.ino policyTick() MLP: obs(18) -> 64 tanh -> 64 tanh -> 1."""
    obs_dim, hid_dim, w0, b0, w1, b1, w2, b2 = policy
    h0 = [0.0] * hid_dim
    for j in range(hid_dim):
        acc = b0[j]
        row = w0[j]
        for i in range(obs_dim):
            acc += row[i] * obs[i]
        h0[j] = math.tanh(acc)

    h1 = [0.0] * hid_dim
    for j in range(hid_dim):
        acc = b1[j]
        row = w1[j]
        for i in range(hid_dim):
            acc += row[i] * h0[i]
        h1[j] = math.tanh(acc)

    out = b2
    for i in range(hid_dim):
        out += w2[i] * h1[i]
    return clamp(out, -1.0, 1.0)


def main():
    global armed

    policy = load_policy(POLICY_HEADER)
    obs_dim = policy[0]
    frame_dim = len(P_SCALE)
    if obs_dim != frame_dim * P_STACK:
        raise ValueError(
            f"Expected POLICY_OBS={frame_dim * P_STACK}, got {obs_dim}"
        )

    nonideal_all = _flag("TEETER_NONIDEAL", True)
    use_accel_noise = nonideal_all and _flag("TEETER_ACCEL_NOISE", True)
    use_gyro_noise = nonideal_all and _flag("TEETER_GYRO_NOISE", True)
    use_motor_deadzone = nonideal_all and _flag("TEETER_MOTOR_DEADZONE", True)
    use_torque_ripple = nonideal_all and _flag("TEETER_TORQUE_RIPPLE", True)
    use_backlash = nonideal_all and _flag("TEETER_BACKLASH", True)
    use_vibration = nonideal_all and _flag("TEETER_VIBRATION", True)
    drive_target = clamp(
        float(os.environ.get("TEETER_DRIVE_TARGET", "0.0")),
        -DRIVE_MAX,
        DRIVE_MAX,
    )

    rng = random.Random(NOISE_SEED)

    robot = Robot()
    basic_step = robot.getBasicTimeStep()
    step_ms = int(round(basic_step))
    if not math.isclose(step_ms, basic_step):
        # Robot.step accepts integer milliseconds; use two 2.5 ms world steps (200 Hz).
        step_ms = int(round(2.0 * basic_step))
    dt = step_ms / 1000.0
    policy_every = max(1, int(round(P_PERIOD_S / dt)))

    motor = robot.getDevice("drive motor")
    motor.setPosition(float("inf"))
    motor.setVelocity(MOTOR_NOLOAD_SPEED)

    accelerometer = robot.getDevice("imu accelerometer")
    gyroscope = robot.getDevice("imu gyro")
    axle_sensor = robot.getDevice("axle position")
    accelerometer.enable(step_ms)
    gyroscope.enable(step_ms)
    axle_sensor.enable(step_ms)

    # Filter & policy state (matches teeter_web.ino policyReset)
    pitch = 0.0
    v_ref = 0.0
    p_pv = 0.0
    p_px = 0.0
    u_pol = 0.0
    u_applied = 0.0
    p_obs = [0.0] * obs_dim
    p_tick = policy_every - 1
    p_fresh = True

    armed = True
    upright_since_ms = None
    elapsed_ms = 0

    # Simulated hardware / nonideality state
    previous_axle = None
    motor_voltage = 0.0
    motor_angle = 0.0
    motor_speed = 0.0
    previous_gear_torque = 0.0
    gyro_drift = 0.0
    flex_pos = 0.0
    flex_vel = 0.0
    vib_phase = rng.uniform(0.0, 2.0 * math.pi)
    flex_omega = 2.0 * math.pi * FLEX_FREQ_HZ

    def reset_policy_state():
        nonlocal v_ref, p_pv, p_px, u_pol, u_applied, p_tick, p_fresh, motor_voltage
        v_ref = 0.0
        p_pv = 0.0
        p_px = 0.0
        u_pol = 0.0
        u_applied = 0.0
        p_tick = policy_every - 1
        p_fresh = True
        motor_voltage = 0.0

    while robot.step(step_ms) != -1:
        elapsed_ms += step_ms

        raw_accel = list(accelerometer.getValues())
        raw_gyro = list(gyroscope.getValues())
        axle_angle = axle_sensor.getValue()
        if previous_axle is None:
            previous_axle = axle_angle
            motor_angle = axle_angle
        axle_speed = (axle_angle - previous_axle) / dt

        # --- Simulated sensor nonidealities (IMU noise, gyro bias/drift, vibration) ---
        acceleration = raw_accel
        gyro = raw_gyro

        if use_vibration:
            activity = clamp(
                0.5 * abs(motor_speed) / MOTOR_NOLOAD_SPEED
                + 0.5 * abs(previous_gear_torque) / MOTOR_STALL_TORQUE,
                0.0,
                1.0,
            )
            vib_phase += 2.0 * math.pi * VIB_FREQ_HZ * dt
            vib_s = math.sin(vib_phase)
            vib_c = math.cos(vib_phase * 1.7 + 0.4)
            flex_acc = (
                -flex_omega * flex_omega * flex_pos
                - 2.0 * FLEX_ZETA * flex_omega * flex_vel
            )
            flex_vel += flex_acc * dt
            flex_pos += flex_vel * dt
            acceleration[0] += VIB_ACCEL_AMP * activity * vib_s + FLEX_ACCEL_ARM * flex_acc
            acceleration[2] += 0.5 * VIB_ACCEL_AMP * activity * vib_c
            gyro[1] += VIB_GYRO_AMP * activity * vib_s + flex_vel

        if use_accel_noise:
            acceleration[0] += rng.gauss(0.0, ACCEL_NOISE_STD)
            acceleration[1] += rng.gauss(0.0, ACCEL_NOISE_STD)
            acceleration[2] += rng.gauss(0.0, ACCEL_NOISE_STD)

        if use_gyro_noise:
            gyro_drift = clamp(
                gyro_drift + rng.gauss(0.0, GYRO_DRIFT_STD * math.sqrt(dt)),
                -GYRO_DRIFT_LIMIT,
                GYRO_DRIFT_LIMIT,
            )
            gyro[0] += rng.gauss(0.0, GYRO_NOISE_STD)
            gyro[1] += GYRO_BIAS + gyro_drift + rng.gauss(0.0, GYRO_NOISE_STD)
            gyro[2] += rng.gauss(0.0, GYRO_NOISE_STD)

        # --- Firmware-style complementary filter & arming logic ---
        pitch_from_accelerometer = math.atan2(-acceleration[0], acceleration[2])
        pitch_rate = gyro[1]
        pitch = wrap(pitch + pitch_rate * dt)

        magnitude_g = math.sqrt(sum(value * value for value in acceleration)) / 9.81
        if abs(magnitude_g - 1.0) < ACC_GATE_G:
            pitch = wrap(pitch + wrap(pitch_from_accelerometer - pitch) * dt / FILTER_TAU)

        th = pitch - math.radians(TRIM_DEG)
        pitch_deg = math.degrees(th)

        if not armed:
            if abs(pitch_deg) < ARM_DEG:
                if upright_since_ms is None:
                    upright_since_ms = elapsed_ms
                elif elapsed_ms - upright_since_ms >= ARM_MS:
                    armed = True
                    reset_policy_state()
            else:
                upright_since_ms = None

        if not armed:
            motor.setTorque(0.0)
            motor_voltage = 0.0
            u_applied = 0.0
            motor_angle = axle_angle
            motor_speed = axle_speed
            previous_gear_torque = 0.0
            previous_axle = axle_angle
            continue

        if abs(pitch_deg) > FALL_DEG:
            armed = False
            upright_since_ms = None
            motor.setTorque(0.0)
            reset_policy_state()
            motor_angle = axle_angle
            motor_speed = axle_speed
            previous_gear_torque = 0.0
            previous_axle = axle_angle
            continue

        # --- RL policy tick (mirrors teeter_web.ino lines 538-542 & policyTick()) ---
        v_ref += clamp(drive_target - v_ref, -DRIVE_ACC * dt, DRIVE_ACC * dt)
        p_pv += (u_applied * P_W_MODEL * WHEEL_RADIUS - p_pv) * dt / V_EST_TAU
        p_px = clamp(p_px + (p_pv - v_ref) * dt, -POSITION_LIMIT, POSITION_LIMIT)

        p_tick += 1
        if p_tick >= policy_every:
            p_tick = 0
            frame = [
                th * P_SCALE[0],
                pitch_rate * P_SCALE[1],
                p_pv * P_SCALE[2],
                p_px * P_SCALE[3],
                v_ref * P_SCALE[4],
                u_applied * P_SCALE[5],
            ]
            if p_fresh:
                p_obs = frame * P_STACK
                p_fresh = False
            else:
                p_obs = frame + p_obs[:-frame_dim]
            u_pol = policy_forward(policy, p_obs)

        # Policy outputs raw motor command straight to drive(); no dead-zone step added.
        command = u_pol
        u_applied = u_pol

        # --- Simulated actuator nonidealities (lag, dead-zone, ripple, gearbox backlash) ---
        motor_voltage += (command - motor_voltage) * dt / MOTOR_LAG
        effective_voltage = (
            apply_motor_deadzone(motor_voltage) if use_motor_deadzone else motor_voltage
        )

        if use_backlash:
            sub_dt = dt / BACKLASH_SUBSTEPS
            torque_accum = 0.0
            for i in range(BACKLASH_SUBSTEPS):
                frac = (i + 1) / BACKLASH_SUBSTEPS
                axle_a = previous_axle + (axle_angle - previous_axle) * frac
                em_torque = MOTOR_STALL_TORQUE * (
                    effective_voltage - motor_speed / MOTOR_NOLOAD_SPEED
                )
                if use_torque_ripple:
                    ripple_gain = 1.0 + TORQUE_RIPPLE_FRAC * (
                        0.65 * math.sin(12.0 * motor_angle)
                        + 0.35 * math.sin(3.0 * motor_angle + 0.7)
                    )
                    cogging = COGGING_TORQUE * math.sin(6.0 * motor_angle)
                    em_torque = em_torque * ripple_gain + cogging

                play = motor_angle - axle_a
                if abs(play) <= BACKLASH_HALF:
                    gear_torque = 0.0
                else:
                    penetration = play - math.copysign(BACKLASH_HALF, play)
                    rel_speed = motor_speed - axle_speed
                    gear_torque = clamp(
                        GEAR_STIFFNESS * penetration + GEAR_DAMPING * rel_speed,
                        -MOTOR_STALL_TORQUE * 1.5,
                        MOTOR_STALL_TORQUE * 1.5,
                    )
                rotor_torque = em_torque - gear_torque - ROTOR_DAMPING * motor_speed
                motor_speed += (rotor_torque / ROTOR_INERTIA) * sub_dt
                motor_angle += motor_speed * sub_dt
                torque_accum += gear_torque
            applied_torque = clamp(
                torque_accum / BACKLASH_SUBSTEPS,
                -MOTOR_STALL_TORQUE,
                MOTOR_STALL_TORQUE,
            )
        else:
            applied_torque = MOTOR_STALL_TORQUE * (
                effective_voltage - axle_speed / MOTOR_NOLOAD_SPEED
            )
            if use_torque_ripple:
                ripple_gain = 1.0 + TORQUE_RIPPLE_FRAC * (
                    0.65 * math.sin(12.0 * axle_angle)
                    + 0.35 * math.sin(3.0 * axle_angle + 0.7)
                )
                cogging = COGGING_TORQUE * math.sin(6.0 * axle_angle)
                applied_torque = applied_torque * ripple_gain + cogging
            applied_torque = clamp(applied_torque, -MOTOR_STALL_TORQUE, MOTOR_STALL_TORQUE)
            motor_angle = axle_angle
            motor_speed = axle_speed

        if use_vibration:
            torque_step = applied_torque - previous_gear_torque
            flex_vel = clamp(
                flex_vel + FLEX_IMPACT_GAIN * torque_step * dt,
                -0.08,
                0.08,
            )
        previous_gear_torque = applied_torque
        previous_axle = axle_angle

        motor.setTorque(applied_torque)


if __name__ == "__main__":
    main()
