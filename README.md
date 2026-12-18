# Teeter

Teeter is a small balancing robot for learning robotics: one TT gearmotor with a wheel on each end of its shaft,
two 18650 cells, an ESP32, an MPU-6050 IMU and an MX1508 motor driver, in a printed body that snaps together.
You build it, balance it with a PID loop, then train a neural network in simulation to do the same job.

Website: https://teeter.buildrobotz.com. The step-by-step guides, as web pages and as one PDF with the print files and
wiring sheet, come by email from https://teeter.buildrobotz.com/guide/. The same guides are in `guide/` here.

![Teeter's snap-together body](out/snap/render_snap.png)

**Status:** built, and balancing on the PID: on 2026-12-04 the robot stood on gains tuned by hand through the
`teeter_web` page and drove forward and back. The learned policy, trained in simulation, has also balanced the real
robot after a handover from the PID, with more jitter than the PID. The 60 s PID pass test has not been recorded yet.

## Three parts

| Part | What you do | Guide |
|---|---|---|
| 1. Build | Buy the parts, print the body, snap it together, wire it, power it up, run the motor test | [`guide/build.md`](guide/build.md) |
| 2. PID control | Flash the balancer, find the IMU mounting, tune the gains from a web page on your phone | [`guide/pid.md`](guide/pid.md) |
| 3. Reinforcement learning | Train a policy in MuJoCo, check it against the PID, export it to the ESP32, run it beside the PID | [`guide/rl.md`](guide/rl.md) |

**The PID part passes when** the robot stands for 60 s on a flat floor, recovers when released from 8 degrees,
and survives light pokes; and its measured wobble, motor speed and dead zone have been fed back into `sim.py`.

## Parts

Prices are pack unit prices from listings, mostly unconfirmed: check them before you order.

| Part | Qty | About |
|---|---|---|
| Dual-shaft TT gearmotor 1:48 | 1 | $3.00 |
| 65 mm TT wheel | 2 | $4.00 |
| ESP32 DevKit (classic WROOM-32) | 1 | $7.00 |
| GY-521 MPU-6050 | 1 | $2.60 |
| MX1508 motor driver | 1 | $1.60 |
| Mini360 buck (set to 5.0 V) | 1 | $0.90 |
| 2S BMS with balancing | 1 | $1.60 |
| 2 x 18650 holder, series | 1 | $1.75 |
| 18650 cells | 2 | on hand |
| PTC fuse 3 A, power switch | 1 each | $1.30 |
| 470 uF 16 V, 100 nF (2), 100k (3), 33k | | $0.95 |
| JST-XH 2-pin pair | 2 | $1.60 |
| DC 5.5 x 2.1 mm jack on a pigtail | 1 | $0.70 |
| Perfboard scrap, header pins, Dupont jumpers | | $1.35 |
| Zip ties, a hook-and-loop strap, wire | | $2.00 |
| A second hook-and-loop strap (both up to 12 mm wide), double-sided foam tape | | not priced |
| PLA | 24 g | $0.39 |
| **Total** | | **about $31** |

The priced rows add up to $30.74. An 8.4 V 1 A Li-ion charger is about $10 more if you do not have one. No screws, nuts
or bolts.

## What is in this repository

| Path | What |
|---|---|
| `guide/` | The three step-by-step guides and the front page. The website is built from them |
| `snap.py`, `cadlib.py`, `render.py` | The body: geometry, design check (`out/snap/design.md`), print files (`out/snap/print/`), pictures |
| `docs/` | Electronics (`electronics.md`, schematic, the one-page wiring sheet `wiring_page.pdf`) and the body (`snap.md`) |
| `firmware/` | `teeter_motor_test` (run first), `teeter_web` (balancer with a WiFi tuning page), `teeter_balance` (the same balancer, serial only) |
| `sim.py`, `out/` | MuJoCo simulation of the robot and the PID, gain search, results (`out/sim.md`) |
| `rl/` | Reinforcement learning: environment, training, evaluation, export to `firmware/teeter_web/policy.h` |
| `site/` | The website builder; `site/dist/` is the built site |
| `archive/` | Two earlier bodies and a wheel sensor, kept for reference |

Python tools: `pip install -r requirements.txt`. Arduino sketches: board "ESP32 Dev Module" (`esp32:esp32:esp32`).

## Related robots

Tailwhip (https://tailwhip.buildrobotz.com) is a larger balancing robot that reuses Teeter's electronics and
firmware. Ouro (https://ouro.buildrobotz.com) is another BuildRobotz robot to build.

## Licence

Code (Python, Arduino sketches, JavaScript, build scripts) is MIT. Documentation, website text, drawings, CAD
models and print files are CC BY-SA 4.0. See `LICENSE`. Building it involves lithium-ion cells, soldering and
moving parts: you do so at your own risk.
