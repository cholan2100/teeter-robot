---
slug: rl
order: 3
nav: RL
title: Part 3: train a policy with reinforcement learning
lede: Train a small neural network in a MuJoCo simulation of Teeter, check it against the PID, put it on the ESP32 and run it beside the PID.
fact: steps = rl/README.md: PPO, about (\d+ minutes for \d+ M steps on a \d+-core laptop)
fact: obs = rl/export_policy.py: OBS, HID = (\d+), \d+
fact: hid = rl/export_policy.py: OBS, HID = \d+, (\d+)
fact: kb = rl/README.md: about [\d,]+ numbers, (\d+ KB) of flash
fact: pol_still = out/rl_eval.json: \"policy\": \" *(\d+ of \d+)
fact: pid_still = out/rl_eval.json: \"pid_sim\": \" *(\d+ of \d+)
fact: fall_deg = firmware/teeter_web/teeter_web.ino: FALL_DEG = (\d+)(?:\.0)?f
fact: rob_still = out/rl_eval.json: \"pid_robot\": \" *(\d+ of \d+)
---
[[warning Expect jitter | The policy balances the real robot after a handover from the PID, but it jitters more than the PID. The simulator's motor numbers are estimates, and the one comparison so far says they are off: the gains tuned by hand on the real robot balance it well, but balance only {{rob_still}} simulated robots. Run the policy in shadow first, and fit the simulator to your robot to calm it down.]]

**What you train.** A network with {{obs}} inputs, two layers of {{hid}} and one output takes the PID's place: 100 times a second it reads the same numbers the firmware already has (pitch, pitch rate, estimated wheel speed and position, the drive target, its last command) and outputs the motor command. Training runs thousands of simulated robots, each with different mass, motor strength, gearbox slack and sensor errors, and rewards the network for keeping them upright and still. In the run that made `rl/policies/teeter.zip`, standing still for 20 s, the policy kept {{pol_still}} random simulated robots up against {{pid_still}} for the PID with the simulator's gains.

You need a laptop with Python 3.11 and the robot from [part 2](pid.html), balancing on its PID.

## Set up Python

From the top of the repository:

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python rl/plant.py
```

`plant.py` checks the training simulator against `sim.py`, the simulator the PID gains came from.

**Check:** it prints `PARITY OK`.

**If it does not work:** a missing module means the install did not finish; run the `pip install` line again and read its last error.

## Train

```bash
.venv/bin/python rl/train.py
```

It prints a line per update: the return, how long the robots stay up, how often they fall. On the reference machine it took {{steps}}. For a quick look first, add `--steps 1000000`. Watch it in TensorBoard with `tensorboard --logdir rl/runs`.

**Check:** it ends with `saved .../rl/policies/teeter.zip`, and in the last lines "fell" is well below where it started.

**If it does not work:** if the return stops rising and "fell" stays high, train on from where it stopped with `--init rl/policies/teeter.zip`.

## Compare it with the PID

```bash
.venv/bin/python rl/evaluate.py
```

It runs your policy and two PIDs on the same 60 random simulated robots: standing still, then released at 5 degrees and shoved twice. The policy runs through the same float arithmetic the ESP32 uses.

**Check:** the table shows how many robots each controller kept up. Your policy should keep at least as many up as the PID with the simulator's gains.

**If it does not work:** train longer, or compare your numbers with the [published run](simulation.html#where-it-stands-2026-12-04).

## Export it to the ESP32

```bash
.venv/bin/python rl/export_policy.py
```

This writes `firmware/teeter_web/policy.h`: the network's weights as C arrays, about {{kb}} of flash.

**Check:** it prints the parameter count and `max |numpy - torch|` of about 1e-7: the C version and the trained network agree.

**If it does not work:** a shape error means the network size in `train.py` and `export_policy.py` no longer match.

## Run it in shadow

Flash `teeter_web` again, as in part 2, and let the robot balance on the PID. The plot now has a third, dashed line: what the policy would have commanded. The policy runs every step; it just does not drive the motor yet.

**Check:** the dashed line moves with the PID's line, the same way at the same time.

**If it does not work:** if it sits at the rail or moves opposite, do not hand over. Fit the simulator to your robot (the last step), retrain, and try again.

## Hand over to the policy

Hold the robot loosely and choose "RL policy" under Controller. The {{fall_deg}} degree cut-off and STOP work the same as for the PID. Choose "PID" to go back; you can switch while it balances.

**Check:** it keeps balancing on the policy, and goes back to the PID when you switch.

**If it does not work:** press STOP or choose "PID". Expect jitter: in simulation the policy's command changes about ten times as much per step as the hand-tuned PID's. Fit the simulator and retrain.

## Fit the simulator to your robot

While it stands on the PID, left alone, download a log from the page ("Download last 20 s (CSV)"). Then:

```bash
.venv/bin/python rl/fit.py stand1.csv
.venv/bin/python rl/train.py --init rl/policies/teeter.zip --steps 4000000
```

`fit.py` runs the same PID on thousands of random simulated robots and keeps the ones that behave most like your log. Their spread becomes the new training range, and the second line trains on inside it.

**Check:** `fit.py` writes `out/fit.json` and prints the narrowed ranges.

**If it does not work:** one standing log narrows only one or two numbers. Logs with different gains, a log with a push in it, the robot's weight and its measured no-load wheel speed narrow more. See [fitting the simulator]({{repo_url}}/blob/main/rl/README.md#fitting-the-simulator-to-the-robot).
