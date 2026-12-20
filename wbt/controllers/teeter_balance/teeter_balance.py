import math
from controller import Robot


WHEEL_RADIUS = 0.0325
MOTOR_NOLOAD_SPEED = 21.0
MOTOR_STALL_TORQUE = 0.08
MOTOR_LAG = 0.015
FILTER_TAU = 0.5
SPEED_TAU = 0.08
DEADZONE = 0.005
KP = 1.6
KD = 0.19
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


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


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

pitch = 0.0
previous_axle = None
speed_estimate = 0.0
position_estimate = 0.0
integral = 0.0
previous_command = 0.0
motor_voltage = 0.0
armed = True
upright_since_ms = None
elapsed_ms = 0

while robot.step(step_ms) != -1:
    elapsed_ms += step_ms
    acceleration = accelerometer.getValues()
    gyro = gyroscope.getValues()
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

    axle_angle = axle_sensor.getValue()
    if previous_axle is None:
        axle_speed = 0.0
    else:
        axle_speed = (axle_angle - previous_axle) / dt
    previous_axle = axle_angle

    if not armed:
        motor.setTorque(0.0)
        motor_voltage = 0.0
        previous_command = 0.0
        continue

    speed_estimate += (
        previous_command * MOTOR_NOLOAD_SPEED * WHEEL_RADIUS - speed_estimate
    ) * dt / SPEED_TAU
    position_estimate = max(
        -POSITION_LIMIT,
        min(POSITION_LIMIT, position_estimate + speed_estimate * dt),
    )
    pitch_error = pitch - math.radians(TRIM_DEG)
    integral = max(
        -INTEGRAL_LIMIT,
        min(INTEGRAL_LIMIT, integral + pitch_error * dt),
    )

    command = max(
        -1.0,
        min(
            1.0,
            KP * pitch_error
            + KD * pitch_rate
            + KI * integral
            + KV * speed_estimate
            + max(
                -POSITION_TERM_LIMIT,
                min(POSITION_TERM_LIMIT, KX * position_estimate),
            ),
        ),
    )
    previous_command = command
    if abs(command) > 0.005:
        command = max(-1.0, min(1.0, command + math.copysign(DEADZONE, command)))

    motor_voltage += (command - motor_voltage) * dt / MOTOR_LAG
    torque = MOTOR_STALL_TORQUE * (
        motor_voltage - axle_speed / MOTOR_NOLOAD_SPEED
    )
    if abs(pitch_deg) > FALL_DEG:
        armed = False
        motor.setTorque(0.0)
        speed_estimate = 0.0
        motor_voltage = 0.0
        integral = 0.0
        position_estimate = 0.0
        previous_command = 0.0
        continue

    motor.setTorque(max(-MOTOR_STALL_TORQUE, min(MOTOR_STALL_TORQUE, torque)))
