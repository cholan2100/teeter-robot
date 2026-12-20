from controller import Robot


robot = Robot()
step_ms = int(round(robot.getBasicTimeStep()))

motor = robot.getDevice("drive motor")
motor.setPosition(float("inf"))
motor.setTorque(0.0)

while robot.step(step_ms) != -1:
    pass
