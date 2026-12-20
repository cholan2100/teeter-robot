import math
from controller import Robot


WHEEL_RADIUS = 0.0325
MOTOR_NOLOAD_SPEED = 21.0
MOTOR_STALL_TORQUE = 0.08
MOTOR_LAG = 0.015
FILTER_TAU = 0.5
SPEED_TAU = 0.08
DEADZONE = 0.10
KP = 1.62
KD = 0.37
KV = 2.4202
KX = 0.1372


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

pitch = None
previous_axle = None
speed_estimate = 0.0
position_estimate = 0.0
previous_command = 0.0
motor_voltage = 0.0

while robot.step(step_ms) != -1:
    acceleration = accelerometer.getValues()
    gyro = gyroscope.getValues()
    pitch_from_accelerometer = math.atan2(-acceleration[0], acceleration[2])

    if pitch is None:
        pitch = pitch_from_accelerometer
    pitch = wrap(pitch + gyro[1] * dt)

    magnitude = math.sqrt(sum(value * value for value in acceleration))
    if abs(magnitude - 9.81) < 0.25 * 9.81:
        pitch = wrap(pitch + wrap(pitch_from_accelerometer - pitch) * dt / FILTER_TAU)

    axle_angle = axle_sensor.getValue()
    if previous_axle is None:
        axle_speed = 0.0
    else:
        axle_speed = (axle_angle - previous_axle) / dt
    previous_axle = axle_angle

    speed_estimate += (
        previous_command * MOTOR_NOLOAD_SPEED * WHEEL_RADIUS - speed_estimate
    ) * dt / SPEED_TAU
    position_estimate = max(
        -0.5, min(0.5, position_estimate + speed_estimate * dt)
    )

    command = max(
        -1.0,
        min(
            1.0,
            KP * pitch
            + KD * gyro[1]
            + KV * speed_estimate
            + max(-0.1, min(0.1, KX * position_estimate)),
        ),
    )
    previous_command = command
    if abs(command) > 0.005:
        command = max(-1.0, min(1.0, command + math.copysign(DEADZONE, command)))

    motor_voltage += (command - motor_voltage) * dt / MOTOR_LAG
    torque = MOTOR_STALL_TORQUE * (
        motor_voltage - axle_speed / MOTOR_NOLOAD_SPEED
    )
    motor.setTorque(max(-MOTOR_STALL_TORQUE, min(MOTOR_STALL_TORQUE, torque)))
