# A learned policy in place of the PID

> **Balances the real robot, with jitter.** Handed over from the PID, the policy kept the robot up, but its command
> is busier than the PID's. The simulator's motor
> numbers are estimates, and the one comparison there is says they are off: the gains tuned by hand on the real
> robot balance it well, and the same gains balance only a minority of the simulated robots (see `evaluate.py`).
> Run the policy in shadow first (below), and fit the simulator to logs to smooth it out.

Teeter normally balances on a PID. This folder trains a small neural network to do the PID's job: read the
same numbers the firmware already has, 100 times a second, and output the motor command. It also takes the drive
target, so it balances and rolls forward or back.

## The pieces

| File | What it does |
|---|---|
| `plant.py` | The robot as physics: MuJoCo body, TT motor, gearbox slack, IMU noise, one firmware tick per call. It is `../sim.py`'s rollout cut loose from the PID. `python plant.py` checks it against `sim.py` (same wobble and drift to the third decimal). Uses the snap body (`../out/snap/model.json`). |
| `env.py` | The training environment. Every episode is a different robot: mass, centre of mass, motor strength and speed, dead zone, gearbox slack, battery voltage, IMU tilt. It is shoved at random and given drive targets. |
| `train.py` | PPO, about 20 minutes for 8 M steps on a 10-core laptop. Writes `policies/teeter.zip`. |
| `evaluate.py` | The policy against two PIDs (the simulator's gains, and the gains tuned on the real robot) on the same 60 random robots. Writes `../out/rl_eval.json`. |
| `export_policy.py` | Turns the policy into `../firmware/teeter_web/policy.h` and checks the numbers match. |
| `fit.py` | Takes logs of the real robot standing on the PID and narrows the ranges `env.py` randomises over. |

## Where it stands (2026-12-04)

`policies/teeter.zip`: 8 M steps, then 4 M more with a heavier penalty on command jumps. On 60 random simulated
robots (`evaluate.py`, full table in `../out/rl_eval.json`):

| Test | Policy | PID, simulator's gains | PID, gains tuned on the robot |
|---|---|---|---|
| Standing still 20 s: stay up | 59 of 60 | 56 of 60 | 38 of 60 |
| ... wobble, drift | 1.19 deg, 17 cm | 1.64 deg, 37 cm | 1.15 deg, 98 cm |
| Released at 5 deg, shoved twice: stay up | 56 of 60 | 52 of 60 | 34 of 60 |
| Command change per tick (rms) | 0.042 | 0.054 | 0.004 |
| Drive 0.15 m/s for 5 s, then stop | 59 of 60 up, 0.11 m/s | not simulated | not simulated |

Two warnings in that table. The robot's own gains fail on a third of the simulated robots, so the simulator is not
the robot yet. And the policy's command is ten times busier than the hand-tuned PID's; the simulator's default PID
was that busy too, and on the real robot it jittered. Expect the same from this policy until the simulator is
fitted and it is retrained. On the real robot it did just that: handed over from the PID, it balanced, and it jittered.

## What the policy sees

Six numbers, computed in the firmware by the same lines `env.py` uses, three time steps stacked (18 inputs):

1. pitch from the filter, minus trim
2. pitch rate from the gyro
3. wheel speed from the motor model (there is no wheel sensor)
4. position: that speed minus the drive target, added up
5. the drive target
6. the command it sent last step

One output: the motor command, -1 to 1. The network is two layers of 64, about 5,400 numbers, 21 KB of flash.

## The loop

From this folder, with the packages in `../requirements.txt` installed:

```bash
python train.py
```

```bash
python evaluate.py
```

```bash
python export_policy.py
```

Then flash `firmware/teeter_web`. On the page:

1. Balance on the PID as usual. The plot now has a third, dashed line: what the policy would have commanded.
   It should move with the PID's line, the same way at the same time. If it sits at the rail, or moves opposite,
   do not hand over.
2. Hold the robot loosely, choose "RL policy" under Controller. The 22 degree cut-off and STOP work the same.
3. Choose "PID" to go back. You can switch while it balances.

## Fitting the simulator to the robot

While the robot stands on the PID, left alone, download a log (the page's CSV button, or
`curl -o stand1.csv http://teeter.local/log.csv`). Then:

```bash
python fit.py stand1.csv
```

It measures how much the pitch wobbles, how hard the motor works and how fast the back-and-forth is, runs the
same PID with the same gains on a few thousand random simulated robots, and keeps the ones that behave most like
the log. Their spread becomes the new training range (`../out/fit.json`). Then continue training inside it:

```bash
python train.py --init policies/teeter.zip --steps 4000000
```

One standing log narrows only one or two parameters (in a test on a made-up robot: motor strength to half its
range, gearbox slack to 70 %, the rest untouched). Logs with different gains, and a log with a push in it, narrow
more. Weighing the robot and measuring the no-load wheel speed narrow the most: put those straight into `RANGES`
in `env.py`.
