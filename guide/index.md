---
slug: index
nav: Overview
title: The Teeter build kit
lede: One motor, two wheels and a printed body that snaps together. Build it, balance it with a PID, then train a neural network to balance it.
reference: body | The body | docs/snap.md + out/snap/design.md | viewer=out/snap/print/*.stl | fold=Build log;1. Mass;2. Balance;3. Falls;4. Clearances;5. Snap joints;6. Printed parts;7. Size;8. Summary | lede=The three print files, the motor sizes they are built on, the assembly in full, the design check and the build log.
reference: electronics | Electronics | docs/electronics.md | fold=Design choices;Power tree;Protection chain;Battery sense;Decoupling;Grounds;Sources | lede=The circuit, every wire end to end, the current budget, battery safety and the power-up checklist with a meter reading at each step.
reference: simulation | Simulation | out/sim.md#Side by side;What limits it + rl/README.md#Where it stands;What the policy sees | lede=What the MuJoCo model predicts for the PID, and how the learned policy compares, all in simulation.
fact: cost = README.md: \*\*about (\$\d+)\*\*
fact: mass = out/snap/design.md: \*\*Total\*\* \| \| \*\*(\d+)\*\*
fact: plastic = out/snap/design.md: printed (\d+ g)
fact: height = out/snap/design.md: (\d+) mm tall
fact: hz = firmware/teeter_web/teeter_web.ino: TICK_US = \d+;\s+// (\d+ Hz)
---
This is the build kit: the three step-by-step guides, the reference pages behind them and every file you need. Keep the link from your email; the same files are in one download:

[[pack Download the whole kit (zip)]]

Teeter stands on two wheels that share one motor shaft. It falls over unless a control loop keeps driving the wheels under it, so it is a good first robot for learning how sensing, control and learning fit together.

[[facts Parts=about {{cost}} | Mass=about {{mass}} g | Height={{height}} mm | Printed={{plastic}} of PLA, no screws | Control loop={{hz}} on an ESP32]]

[[status README.md | Where it stands]]

## Three parts, in order

[[path]]

Each step in a guide is one thing to do and one check that it worked. Do not start the next step until the check passes.

## Parts and files

[[table README.md | Parts]]

An 8.4 V Li-ion charger is extra if you do not have one. Everything else (code, print files, drawings) is in the kit download above and in the repository.

[[stl out/snap/print/*.stl]]

[[download docs/wiring_page.pdf | Wiring sheet (PDF, one page)]]

[The repository on GitHub]({{repo_url}})

## Related robots

[Tailwhip](https://tailwhip.buildrobotz.com) is a larger balancing robot that reuses Teeter's electronics and firmware. [Ouro](https://ouro.buildrobotz.com) is another BuildRobotz robot to build.
