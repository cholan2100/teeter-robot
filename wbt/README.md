# Teeter Webots world

Open `worlds/teeter.wbt` in Webots. The `wbt` folder is the Webots project root; its world, controllers, and meshes are contained within it.

The named visual meshes come from the assembled `out/snap/teeter.glb` and are converted back to the CAD frame (X forward, Y left, Z up) and metres. `tt_gearbox` and `tt_can` are fixed visual parts on the chassis. Their masses are already included in the chassis aggregate mass and inertia from `out/snap/model.json`; they are not assigned extra physics bodies. The single Webots `RotationalMotor` drives one hinge axle, with both wheels and the motor shaft rigidly attached to that axle.

Regenerate the per-part Webots OBJ meshes from the assembled GLB with `python wbt/meshes/export_meshes.py` from the repository root. The script can also be given `--source` and `--output-dir` paths.

Chassis and wheel collision shapes are simplified primitives for stable contacts; detailed OBJ meshes are visual-only. The wheel collision cylinders are rotated to align with the axle. The model uses the generated aggregate inertias, with component masses and motor behavior remaining the source model's estimates. `drive motor` is capped at 0.08 N m and 21 rad/s.

Device names: `drive motor`, `axle position`, `imu accelerometer`, `imu gyro`.

The world models tyre-to-ground contact compliance (`ContactProperties` between `"tyre"` and `"ground"` with `coulombFriction 0.9`, `rollingFriction 0.0005 0 0`, `forceDependentSlip 0.001`, `softERP 0.2`, `softCFM 0.002`, and `bounce 0.05`), axle bearing `staticFriction 0.001` N m, and MPU-6050 sensor quantization (`resolution 0.001197` m/s² on the accelerometer and `0.0002663` rad/s on the gyro).

The active `teeter_balance` Python controller starts from the world's upright spawn pose and layers realistic simulated hardware nonidealities between Webots devices and the firmware-style control law:
- IMU accelerometer white noise (`0.08` m/s² RMS per axis)
- Gyro white noise (`0.006` rad/s RMS per axis), static pitch bias (`0.008` rad/s), and slow random-walk drift (clamped to `±0.012` rad/s)
- Motor dead-zone (asymmetric `0.05` forward / `0.06` reverse PWM breakaway offset)
- Motor torque ripple (`±12%` multiplicative + `0.0012` N m cogging)
- Gearbox backlash (`3.5°` total output-shaft slop with sub-stepped spring-damper tooth contact)
- Structural vibration (motor/gearbox buzz plus a damped 16 Hz chassis flex mode excited by torque transitions)

Each nonideality group can be toggled via environment variables (`TEETER_NONIDEAL`, `TEETER_ACCEL_NOISE`, `TEETER_GYRO_NOISE`, `TEETER_MOTOR_DEADZONE`, `TEETER_TORQUE_RIPPLE`, `TEETER_BACKLASH`, `TEETER_VIBRATION`) and seeded via `TEETER_SEED` (default `42`).

With those nonidealities enabled, the controller is tuned to `kp 2.2`, `kd 0.28`, `ki 0.21`, `kv 2.01`, `kx 0.137`, and dead-zone compensation `0.06`. It applies balancing torque immediately, re-arms after 500 ms within 5 degrees if disarmed, and coasts after the pitch exceeds 22 degrees, holding balance with a natural fore-aft sway of roughly `0.7°` AC RMS (`~2.8°` peak-to-peak, `~1.1 s` period).

An alternative `teeter_RLbalance` Python controller is also provided in `controllers/teeter_RLbalance/teeter_RLbalance.py`. It loads the existing exported ESP32 policy directly from `../firmware/teeter_web/policy.h` (`obs(18) -> 64 tanh -> 64 tanh -> 1`, 3 stacked frames at 100 Hz, matching `firmware/teeter_web/teeter_web.ino` and `rl/env.py`) with no extra dependencies and the same hardware nonideality layer (plus optional `TEETER_DRIVE_TARGET`). To run it, set `controller "teeter_RLbalance"` on the `Robot` node in `worlds/teeter.wbt`.
