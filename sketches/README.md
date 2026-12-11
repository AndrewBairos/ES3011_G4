# Robot code: how to finish testing and run the demo

**Task:** drive 1 m, turn 180°, drive 1 m back, carrying a stack of at least 6 blocks. We need one **position-control** script and one **velocity-control** script.

> ## ⚠ Before you start: re-tune and re-calibrate
>
> **None of the numbers in the code are final.** Before the demo you need to:
> 1. **Re-tune the PIDs** ([Step 1](#step-1-re-tune-the-pids-wheels-in-the-air-usb-plugged-in)). The gains come from one session with the wheels in the air on USB power, before the battery problem was found. Treat them as a starting point.
> 2. **Calibrate on the floor** ([Step 3](#step-3-calibrate-on-the-floor-battery-only)). `WHEEL_DIAM_MM = 70`, `TRACK_MM = 92` and `RIGHT_TRIM = 1` are uncalibrated defaults. The robot won't hit the rubric distances until you measure and change them.
>
> Fix the left motor first ([next section](#-fix-first-the-left-motor-cuts-out-on-battery)), because the floor tests need both motors running on battery.

**Rubric targets:**
- Midpoint stop within **2 in (51 mm)** of the 1 m mark.
- Final stop within **4 in (102 mm)** of the start.
- Each trial under **25 s**.
- At least 6 blocks; up to 3 extra blocks score bonus points.
- Unlimited trials within 8 minutes. The best trial counts.

| Sketch | What it does |
|---|---|
| `demo_position` | Competition script, **position control** |
| `demo_velocity` | Competition script, **velocity control** |
| `robot_setup` | Serial console for setup and tuning. Needs the USB cable, so it's only useful with the wheels in the air |

---

## Where things stand (Dec 11)

**Done:**
- Motors found and directions checked: left `0x0A` (+1), right `0x0B` (−1).
- Max speed measured at 91 / 96 rpm. `MAX_RPM` is set to 68 to leave headroom.
- PIDs tuned once, with the wheels in the air on USB power. These gains are a **starting point**, not final. The results are at the bottom of this file, for the report.
- `demo_position` checked with the wheels in the air: 1 m in **4.65 s**, both wheels within **1°** of target, tracking each other closely.

**Not done yet:**
1. **Fix the left motor cutting out on battery.** See the next section. Do this first.
2. **Re-tune the PIDs** (Step 1).
3. **In-air check** of both demos with the new gains (Step 2). `demo_velocity` hasn't been checked with the current gains at all.
4. **Floor calibration** of distance, straightness and turn, for both demos (Step 3). Never done yet.
5. Full runs with blocks (Step 4).

**Ignore** the earlier turn-test results ("0 mm"). The left motor wasn't running at the time.

---

## ⚠ Fix first: the left motor cuts out on battery

**Symptom:**
- With the **USB cable plugged in**, both motors work perfectly.
- On **battery only**, the left motor turns for about 1 second, then stops, while the right keeps going.
- On the floor, the robot drives in circles.
- The left motor and wheel themselves are fine: they turn together, and the motor reports correct positions on USB.

**Already checked:**
- The battery was fully charged.
- The Arduino's green power light stays on.

So it's most likely a weak power connection to the left motor that only shows up when the motors draw current.

**Try, in order.** After each step, test on battery only with the wheels in the air (press RESET):
1. Press the **green board** straight down onto the Arduino, firmly along both rows of pins. It should sit flat with no gap. It's only held by a rubber band.
2. Tug the **red and black battery wires** at the "Bat" terminal. Neither should move.
3. Push every **gray motor plug** fully in: on both motor boards and on the green board. Then gently tug each gray wire where it enters its plug. A wire that slides out is the problem.
4. If it still fails, **show the TA**. It may be a bad cable or motor board.

**Workaround if it can't be fixed:**
1. Keep the robot battery connected.
2. Plug the Arduino's USB into a **USB power bank** (a phone charging battery) instead of the laptop.
3. Tape the power bank to the robot.

Both motors work whenever USB power is connected.

---

## Laptop setup

- The `SimpleSMClib` library must be in `Documents\Arduino\libraries`.
- Arduino IDE: **Tools → Board → Arduino Uno**, and **Tools → Port** set to the robot's COM port.
- Serial Monitor: **115200** baud, line ending **Newline**.
- If uploading fails with *"cleaning build path … too many levels of symbolic links"*:
  1. Close all Arduino IDE windows.
  2. Delete the folder `C:\Users\<you>\AppData\Local\arduino\sketches`. It only holds temporary build files.
  3. Reopen the IDE.

**Important:**
- The **ROBOT CONFIG** block at the top must be **identical in all 3 sketches**. Every sketch writes its PID gains into the motors at startup, so the last one you ran sets the motors.
- The USB cable is short and tugs the loosely mounted Arduino, so **every test on the floor runs without the cable**:
  1. Upload with the robot in the air.
  2. Unplug USB.
  3. Set the robot down and press **RESET**.
- The Arduino's status light is hidden under the green board, so you can't see the countdown. After RESET the robot waits about **5 s**, then moves.

---

## RUN_MODE: what one run does

Near the top of `demo_position` and `demo_velocity`, under *run settings*:

| `RUN_MODE` | The robot… | Use it for |
|---|---|---|
| `1` | drives 1 m and stops | distance and straightness tests |
| `2` | spins one full 360° in place | turn test |
| `0` | does the full demo: 1 m, 180° turn, 1 m back | real runs |

**Set `RUN_MODE = 0` before the real demo.**

---

## Step 1: re-tune the PIDs (wheels in the air, USB plugged in)

1. Prop the robot up so the wheels spin freely. Connect the battery and USB.
2. Upload `robot_setup` and open Serial Monitor (115200, Newline). It sends the config gains to the motors at startup.
3. **Position:** type `ps 360` (a 360° step). It ends with two lines like `L: overshoot 4.5 %, rise 0.520 s, final err -0.20`.
   - **Goal:** `final err` under **2°** on both wheels. About 5% overshoot is fine, because the demo ramps speed up and down smoothly.
   - Error too big: raise Kp with `pg <kp> <ki> <kd>`, e.g. `pg 12 0 0`, then `ps 360` again.
   - Wheel buzzes or rocks back and forth: lower Kp.
   - Keep Ki and Kd at **0**. Small Ki values do almost nothing in these motors, and Kd makes the demo crawl (see Step 2).
4. **Velocity:** type `vs 60` (a 60 rpm step).
   - **Goal:** `final err` under **2 rpm** on both wheels, with little overshoot.
   - Error too big: raise Ki with `vg <kp> <ki> <kd>`, e.g. `vg 10 10 0.1`, then `vs 60` again. Ki values under about 1 do almost nothing; we needed 5 to 8.
   - Speed swings up and down: lower Kp or Ki.
5. Type `cfg`. Copy the printed block over the **ROBOT CONFIG** block in **all 3 sketches** and save each one.

---

## Step 2: check in the air (USB plugged in)

1. Prop the robot up so the wheels spin freely. Connect the battery and USB.
2. Upload `demo_position` with `RUN_MODE = 1`, then open Serial Monitor.
3. It prints `RUN_MODE = 1 (drive 1 m and stop)`, then streams lines like `tgtL:…,L:…,tgtR:…,R:…`.
4. **Good run:**
   - Both wheels spin forward together.
   - `L` and `R` stay within about 15° of `tgtL` and `tgtR`.
   - `Total time` is about **4.7 s**.
   - `Final wheel error` is a few degrees at most.
5. **Bad sign:** `L`/`R` fall hundreds of degrees behind, then race after the target stops changing. That means a Kd gain is too high. This happened with position Kd = 0.4, so position Kd is now 0.
6. Do the same check with `demo_velocity` (lines are `refL:…,L:…`). If it shows the same bad sign, set `VEL_KD` to 0 in all 3 sketches.

---

## Step 3: calibrate on the floor (battery only)

**Required.** The wheel size, track width and trim in the code are defaults, not measurements.

**Setup:**
- Mark a start line and the 1 m line with tape, plus a straight tape line between them.
- Measure everything from the **middle of the axle**, the point halfway between the two wheels.
- After each change, copy the changed value into **all 3 sketches**, re-upload, and run again.
- Repeat until it lands within about 1 cm.

### Position demo (`demo_position`)

**Distance and straightness** (`RUN_MODE = 1`):

| What you see | Change |
|---|---|
| Stopped at X mm instead of 1000 | `WHEEL_DIAM_MM = 70 × X / 1000`. Example: X = 980 gives 68.6 |
| Drifted D mm to the **right** | `RIGHT_TRIM = 1 + D / 5400`. Example: 20 mm right gives 1.0037 |
| Drifted D mm to the **left** | `RIGHT_TRIM = 1 − D / 5400` |

**Turn** (`RUN_MODE = 2`, one 360° spin):
1. Put a small piece of tape on the floor touching the front of the **left wheel**.
2. Run. After the full spin, the wheel should be back exactly at its tape.
3. Measure how far it stopped from the tape along its path: **X mm short** or **X mm past**.
4. Turn error in degrees: `err = X / 0.8`.
5. Update the track width:
   - Short: `TRACK_MM = 92 × 360 / (360 − err)`
   - Past: `TRACK_MM = 92 × 360 / (360 + err)`
   - Example: 8 mm short → err = 10° → `TRACK_MM = 92 × 360 / 350 = 94.6`.

### Velocity demo (`demo_velocity`)

Do the position calibration first. `WHEEL_DIAM_MM`, `TRACK_MM` and `RIGHT_TRIM` are shared, so the velocity demo starts out close.

| Test | What you see | Change |
|---|---|---|
| `RUN_MODE = 1` | Stopped at X mm | `VEL_DIST_TRIM = old × 1000 / X` |
| `RUN_MODE = 2` | Left wheel X mm short or past its tape; err = X / 0.8 | `VEL_TURN_TRIM = old × 360 / (360 ∓ err)` (− if short, + if past) |

---

## Step 4: full runs (`RUN_MODE = 0`)

1. Put the robot on the start line, aimed down the 1 m path. Press RESET and step back.
2. **Expected:** about **12 s** for position, about **14 s** for velocity.
   - The robot cruises at about 250 mm/s (position) and 210 mm/s (velocity), limited by `MAX_RPM`.
   - The "Cruise rpm" line it prints ignores that limit, so ignore it.
3. It pauses 0.5 s at the 1 m mark (the midpoint), turns, and drives back.
4. Check the midpoint stop (≤ 51 mm off) and the final stop (≤ 102 mm off).
5. **Then add blocks:** start with 6. If the stack wobbles, lower `DRIVE_ACCEL` (400 → 250) and/or `DRIVE_SPEED`.

### Fixes during the 8-minute demo window

Change the value and re-upload; it takes about 15 s.

| Problem | Change |
|---|---|
| Stops short or long of 1 m | Position: `WHEEL_DIAM_MM × (actual / 1000)`. Velocity: `VEL_DIST_TRIM × (1000 / actual)` |
| Turn too short or too long | Position: `TRACK_MM × (180 / actual°)`. Velocity: `VEL_TURN_TRIM × (180 / actual°)` |
| Comes back to one side of the start | Turn error: about 17 mm sideways per 1° of turn error over 1 m. Fix the turn |
| Curves on the straights | `RIGHT_TRIM` ± 0.003 |
| Blocks wobble or fall | Lower `DRIVE_ACCEL` (400 → 250) and/or `DRIVE_SPEED` |
| Velocity demo oscillates at stops | Lower `KPOS` (4 → 2) |
| Velocity demo stops short of each target | Raise `KPOS` (4 → 6) or `CREEP_RPM` |

---

## robot_setup console (needs USB; used for Step 1)

Upload it, open Serial Monitor (115200, Newline), and type `help`.

**Useful commands:**

| Command | What it does |
|---|---|
| `scan` | List the motor addresses |
| `jog L` / `jog R` | Turn one wheel 90°; it should roll the robot forward |
| `max` | Measure full speed |
| `pg` / `vg` + `ps` / `vs` | Set gains, then run a step test |
| `cfg` | Print the config block |

The `d` / `t` / `vd` / `vt` floor tests need the cable, so use the RUN_MODE method above instead.

---

## How it works (for the report)

- **Trapezoidal profile.** Every move ramps up at a set acceleration, cruises, then ramps down. A move too short to reach cruise speed uses a triangle profile.
- **Position demo.** Every 20 ms both wheels get the next point on the profile as an angle target (`write_angle`). Each SmartMotor's position PID follows it. Both wheels track the same moving target, so they stay in sync and the robot drives straight. Before the next move, the code waits until both wheels are within 3° (about 1.8 mm).
- **Velocity demo.** The rpm command is the profile speed (feed-forward) plus `KPOS × position error`. Wheel position comes from integrating the measured rpm (trapezoid rule). This outer loop fixes distance errors and keeps the wheels in sync.
- **Turn.** In place about the axle centre. Each wheel travels π × track × 180 / 360, in opposite directions.
- **Geometry.** 70 mm wheels, so 1 m is 1637° of wheel rotation. The track width is 92 mm (estimated from the CAD; refine it with the turn test).

## Tuning results (for the report)

Measured with `robot_setup`, wheels in the air, on Dec 11. Update these tables if you re-tune.

**Position PID**, step tests at Kp = 10, Ki = 0:

| Kd | 90° step overshoot (L/R) | 360° step overshoot (L/R) | 360° final error | Rise time |
|---|---|---|---|---|
| 0 | 16.9 / 18.7 % | 4.5 / 4.7 % | −0.2 / −1.2° | 0.52 s |
| 0.02 | 16.2 / 17.3 % | | | |
| 0.1 | 12.4 / 12.9 % | | | |
| 0.2 | 8.0 / 8.9 % | | | |
| 0.4 | 0.2 / 0.4 % | 0.1 / 0.2 % | −0.4 / −0.6° | 0.52 s |

**Position Kd = 0.4 removes overshoot on single steps, but the demo can't use it.** The demo sends a new target every 20 ms, and with Kd = 0.4 the motors crawled at about 13 rpm instead of following the target at 68 rpm. With Kd = 0, the wheels follow within about 15° and finish within 1°. The demos use **10 / 0 / 0**.

**Velocity PID**, 60 rpm step:

| Kp / Ki / Kd | Overshoot (L/R) | Final error (L/R) |
|---|---|---|
| 10 / 5 / 0 | 13.7 / 16.5 % | 1.7 / 1.5 rpm |
| 10 / 5 / 0.1 | −0.2 / −0.2 % | 1.6 / 1.5 rpm |
| **10 / 8 / 0.1** (used) | 1.2 / 2.7 % | 0.7 / 0.65 rpm |
