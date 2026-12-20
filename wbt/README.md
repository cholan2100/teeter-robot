# Teeter Webots world

Open `worlds/teeter.wbt` in Webots. The `wbt` folder is the Webots project root; its world, controllers, and meshes are contained within it.

The named visual meshes come from the assembled `out/snap/teeter.glb` and are converted back to the CAD frame (X forward, Y left, Z up) and metres. `tt_gearbox` and `tt_can` are fixed visual parts on the chassis. Their masses are already included in the chassis aggregate mass and inertia from `out/snap/model.json`; they are not assigned extra physics bodies. The single Webots `RotationalMotor` drives one hinge axle, with both wheels and the motor shaft rigidly attached to that axle.

Regenerate the per-part Webots OBJ meshes from the assembled GLB with `python wbt/meshes/export_meshes.py` from the repository root. The script can also be given `--source` and `--output-dir` paths.

Chassis and wheel collision shapes are simplified primitives for stable contacts; detailed OBJ meshes are visual-only. The wheel collision cylinders are rotated to align with the axle. The model uses the generated aggregate inertias, with component masses and motor behavior remaining the source model's estimates. `drive motor` is capped at 0.08 N m and 21 rad/s. Gearbox backlash is not modeled.

Device names: `drive motor`, `axle position`, `imu accelerometer`, `imu gyro`.

The active `teeter_idle` Python controller releases the drive motor with zero torque, so the robot falls under gravity without balancing. `teeter_balance` remains available for later work but is not selected by the world.
