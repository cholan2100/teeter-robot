import math
import os
import random
from controller import Robot


# Physical robot parameters
WHEEL_RADIUS = 0.0325
MOTOR_NOLOAD_SPEED = 21.0
MOTOR_STALL_TORQUE = 0.08
MOTOR_LAG = 0.015

# Controller parameters (re-tuned under realistic Webots nonidealities)
FILTER_TAU = 0.5
SPEED_TAU = 0.08
DEADZONE = 0.06
KP = 2.2
KD = 0.28
KI = 0.21
KV = 2.01
KX = 0.137
ARM_DEG = 5.0
FALL_DEG = 22.0
ARM_MS = 500
TRIM_DEG = 0.0
INTEGRAL_LIMIT = 0.20
POSITION_LIMIT = 0.50
POSITION_TERM_LIMIT = 0.10

# Realistic plant/sensor nonideality parameters (MPU-6050, MX1508, 1:48 TT gearmotor)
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


def main():
    global armed

    nonideal_all = _flag("TEETER_NONIDEAL", True)
    use_accel_noise = nonideal_all and _flag("TEETER_ACCEL_NOISE", True)
    use_gyro_noise = nonideal_all and _flag("TEETER_GYRO_NOISE", True)
    use_motor_deadzone = nonideal_all and _flag("TEETER_MOTOR_DEADZONE", True)
    use_torque_ripple = nonideal_all and _flag("TEETER_TORQUE_RIPPLE", True)
    use_backlash = nonideal_all and _flag("TEETER_BACKLASH", True)
    use_vibration = nonideal_all and _flag("TEETER_VIBRATION", True)

    rng = random.Random(NOISE_SEED)

    robot = Robot()
    basic_step = robot.getBasicTimeStep()
    step_ms = int(round(basic_step))
    if not math.isclose(step_ms, basic_step):
        # Robot.step accepts integer milliseconds; use two 2.5 ms world steps.
        step_ms = int(round(2.0 * basic_step))
    dt = step_ms / 1000.0

    motor = robot.getDevice("drive motor")
    motor.setPosition(float("inf"))
    motor.setVelocity(MOTOR_NOLOAD_SPEED)

    accelerometer = robot.getDevice("imu accelerometer")
    gyroscope = robot.getDevice("imu gyro")
    axle_sensor = robot.getDevice("axle position")
    accelerometer.enable(step_ms)
    gyroscope.enable(step_ms)
    axle_sensor.enable(step_ms)

    # Controller state
    pitch = 0.0
    speed_estimate = 0.0
    position_estimate = 0.0
    integral = 0.0
    previous_command = 0.0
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
            # Lightly damped chassis flex mode excited by torque transitions / backlash clicks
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

        magnitude = math.sqrt(sum(value * value for value in acceleration))
        if abs(magnitude - 9.81) < 0.25 * 9.81:
            pitch = wrap(pitch + wrap(pitch_from_accelerometer - pitch) * dt / FILTER_TAU)

        pitch_deg = math.degrees(pitch - math.radians(TRIM_DEG))
        if not armed:
            if abs(pitch_deg) < ARM_DEG:
                if upright_since_ms is None:
                    upright_since_ms = elapsed_ms
                elif elapsed_ms - upright_since_ms >= ARM_MS:
                    armed = True
                    speed_estimate = 0.0
                    motor_voltage = 0.0
                    integral = 0.0
                    position_estimate = 0.0
                    previous_command = 0.0
            else:
                upright_since_ms = None

        if not armed:
            motor.setTorque(0.0)
            motor_voltage = 0.0
            previous_command = 0.0
            motor_angle = axle_angle
            motor_speed = axle_speed
            previous_gear_torque = 0.0
            previous_axle = axle_angle
            continue

        # --- Controller law (no wheel encoder, uses command-based speed estimate) ---
        speed_estimate += (
            previous_command * MOTOR_NOLOAD_SPEED * WHEEL_RADIUS - speed_estimate
        ) * dt / SPEED_TAU
        position_estimate = clamp(
            position_estimate + speed_estimate * dt,
            -POSITION_LIMIT,
            POSITION_LIMIT,
        )
        pitch_error = pitch - math.radians(TRIM_DEG)
        integral = clamp(integral + pitch_error * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT)

        command = clamp(
            KP * pitch_error
            + KD * pitch_rate
            + KI * integral
            + KV * speed_estimate
            + clamp(KX * position_estimate, -POSITION_TERM_LIMIT, POSITION_TERM_LIMIT),
            -1.0,
            1.0,
        )
        previous_command = command
        if abs(command) > 0.005:
            command = clamp(command + math.copysign(DEADZONE, command), -1.0, 1.0)

        if abs(pitch_deg) > FALL_DEG:
            armed = False
            motor.setTorque(0.0)
            speed_estimate = 0.0
            motor_voltage = 0.0
            integral = 0.0
            position_estimate = 0.0
            previous_command = 0.0
            motor_angle = axle_angle
            motor_speed = axle_speed
            previous_gear_torque = 0.0
            previous_axle = axle_angle
            continue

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
