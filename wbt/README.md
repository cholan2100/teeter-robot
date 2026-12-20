# Teeter Webots world

Open `worlds/teeter.wbt` in Webots. The `wbt` folder is the Webots project root; its world, controllers, and meshes are contained within it.

The named visual meshes come from the assembled `out/snap/teeter.glb` and are converted back to the CAD frame (X forward, Y left, Z up) and metres. `tt_gearbox` and `tt_can` are fixed visual parts on the chassis. Their masses are already included in the chassis aggregate mass and inertia from `out/snap/model.json`; they are not assigned extra physics bodies. The single Webots `RotationalMotor` drives one hinge axle, with both wheels and the motor shaft rigidly attached to that axle.

Regenerate the per-part Webots OBJ meshes from the assembled GLB with `python wbt/meshes/export_meshes.py` from the repository root. The script can also be given `--source` and `--output-dir` paths.

Chassis and wheel collision shapes are simplified primitives for stable contacts; detailed OBJ meshes are visual-only. The wheel collision cylinders are rotated to align with the axle. The model uses the generated aggregate inertias, with component masses and motor behavior remaining the source model's estimates. `drive motor` is capped at 0.08 N m and 21 rad/s. Gearbox backlash is not modeled.

Device names: `drive motor`, `axle position`, `imu accelerometer`, `imu gyro`.

The active `teeter_balance` Python controller starts from the world's upright spawn pose and uses the firmware-style complementary pitch filter and motor model with the hand-tuned snap-body gains (`kp 1.6`, `kd 0.19`, `ki 0.21`, `kv 2.01`, `kx 0.137`, dead zone `0.005`). It applies balancing torque immediately, re-arms after 500 ms within 5 degrees if disarmed, and coasts after the pitch exceeds 22 degrees. In Webots these gains produce a small underdamped fore-aft sway while holding balance.
