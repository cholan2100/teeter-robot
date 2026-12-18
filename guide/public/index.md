---
slug: index
title: Teeter, a balancing robot to learn robotics on
lede: One motor, two wheels and a printed body that snaps together. Build it, balance it with a PID, then train a neural network to balance it.
fact: cost = README.md: \*\*about (\$\d+)\*\*
fact: mass = out/snap/design.md: \*\*Total\*\* \| \| \*\*(\d+)\*\*
fact: plastic = out/snap/design.md: printed (\d+ g)
fact: height = out/snap/design.md: (\d+) mm tall
fact: hz = firmware/teeter_web/teeter_web.ino: TICK_US = \d+;\s+// (\d+ Hz)
---
[[hero media/teeter_balancing.mp4 | media/teeter_balancing.jpg | out/snap/teeter.glb | Teeter balancing on its PID.]]

Teeter stands on two wheels that share one motor shaft. It falls over unless a control loop keeps driving the wheels under it, so it is a good first robot for learning how sensing, control and learning fit together.

[[facts Parts=about {{cost}} | Mass=about {{mass}} g | Height={{height}} mm | Printed={{plastic}} of PLA, no screws | Control loop={{hz}} on an ESP32]]

## What you do with it

1. **Build it.** Print three parts, snap them together, wire the ESP32, the IMU and the motor driver, and power it up one check at a time.
2. **Balance it with a PID.** Flash the balancer and tune its gains from a web page on your phone until it stands on its own.
3. **Teach it to balance.** Train a policy in a MuJoCo simulation, check it against the PID, then run it on the robot.

[[signup Get the build guide | The step-by-step guide, free by email. {{steps}} steps across the three parts, each with one check so you know it worked before you move on. With it come the parts list with prices, the three print files and the one-page wiring sheet.]]

[[status README.md | Where it stands]]

## Related robots

[Tailwhip](https://tailwhip.buildrobotz.com) is a larger balancing robot that reuses Teeter's electronics and firmware. [Ouro](https://ouro.buildrobotz.com) is another BuildRobotz robot to build.
