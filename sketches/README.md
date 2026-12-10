# Robot code — how to test and run the demo

| Sketch | What it does |
|---|---|
| `robot_setup` | Serial console for setting the robot up: find the motors, tune the PIDs, calibrate distance and turns |
| `demo_position` | Competition script, **position control**: 1 m out, 180° turn, 1 m back |
| `demo_velocity` | Competition script, **velocity control**: same path |

All three sketches start with the same **ROBOT CONFIG** block. Once the robot is tuned, type `cfg` in `robot_setup` and paste what it prints over that block in **all three** sketches.

**Before you start:**
- The `SimpleSMClib` library must be in `Documents\Arduino\libraries` (already installed on this laptop).
- In the Arduino IDE, set **Board: Arduino Uno** and pick the robot's COM port.
- In Serial Monitor, set the speed to **115200** and the line ending to **Newline**.

---

## 1. Find the motors (about 5 min, wheels off the ground)

Prop the robot on something so the wheels spin freely. Plug in the battery, then the USB cable.

1. Upload `robot_setup` and open Serial Monitor. It scans the I2C bus on boot.
   - You should see **two** addresses, e.g. `0x0A 0x0B`.
   - If you see none, check the JST cables and the battery.
   - If you see only one, both motors may have the same address: ask the TA.
2. Type `addr 0x0A 0x0B`, using the addresses the scan printed. The first is left, the second right; it's a guess for now.
3. Type `jog L`. One wheel turns a quarter turn.
   - If the **right** wheel moved, swap the addresses: `addr 0x0B 0x0A`.
   - If the left wheel turned so the robot would roll **backward**, flip its sign: `dir -1 <right sign>`.
4. Type `jog R` and fix the right wheel the same way.
   - The wheels are mirror images, so expect one sign `+1` and the other `-1`.
5. Type `max`. Both wheels spin at full speed for 2.5 s, then it prints a suggested `MAX_RPM`.
   - Set it with `maxrpm <value>`.
   - The cruise speed in the demos (300 mm/s) needs about **82 rpm**.
   - If max rpm comes out under about 110, lower `DRIVE_SPEED` in both demos to `0.7 × max_rpm × 3.67` mm/s.

## 2. Tune the PIDs (about 10 min, wheels off the ground)

Close Serial Monitor and open **Tools → Serial Plotter** (it can also send commands). Each test plots 3 s, then prints overshoot, rise time and final error for each wheel.

**Position:**
1. Type `ps 360`. This is a one-revolution step.
2. Increase Kp with `pg <kp> 0 0`, e.g. `pg 2 0 0`, then `ps 360` again. Stop when the response is fast with a little overshoot.
3. Add Kd to remove the overshoot, e.g. `pg 2 0 0.05`.
4. If the final error is more than about 2°, add a small Ki, e.g. `pg 2 0.02 0.05`.
5. Goal: **overshoot under 5 %, final error under 2°**.

**Velocity:**
1. Type `vs 80`.
2. Tune with `vg <kp> <ki> <kd>`. Raise Kp until it reaches speed quickly, then add Ki until the final error is about 0.
3. Goal: **little overshoot, no oscillation, final error under 2 rpm**.

When you're done, type `cfg`, copy the block it prints, and **save it somewhere**. Opening Serial Monitor or Plotter resets the board, and `robot_setup` then goes back to the values in its code.

## 3. Calibrate distance and turning (about 10 min, on the floor)

Mark a start line with tape. The robot's reference point is the **middle of the axle** (between the wheels). Keep the USB cable loose so it doesn't pull the robot.

| Test | Command | Measure | Then type |
|---|---|---|---|
| Distance | `d 1000` | How far the axle moved, in mm | `cald <mm>`, e.g. `cald 982` |
| Turn | `t 720` (two full spins left) | How many degrees it really turned, e.g. stopped 10° short means 710 | `calt <deg>` |
| Straightness | `d 1000` | Which way it drifts sideways | Veers right: `trim 1.005`. Veers left: `trim 0.995`. Repeat until straight. |
| Velocity distance | `vd 1000` | Distance in mm | `calvd <mm>` |
| Velocity turn | `vt 720` | Degrees turned | `calvt <deg>` |

- Repeat each test until it lands within about 1 cm or 1°.
- Each `cal…` command prints an updated config block.
- Use `t 720` rather than `t 180` for the turn test: the error is 4× bigger and easier to see.

Then paste the final `cfg` block into **demo_position**, **demo_velocity** and **robot_setup**.

## 4. Run the demo

1. Upload `demo_position` or `demo_velocity`, then unplug USB. It runs on the battery.
2. Put the robot on the start mark with the axle on the line, aimed down the 1 m path.
3. Press **RESET** on the Arduino or power-cycle the battery. The LED blinks for 3 s, stays on while driving, and goes off when finished.
   - Fast blinking means a motor wasn't found. Check the cables or the `LEFT_ADDR`/`RIGHT_ADDR` values.
4. Expected run: about **11 s** in total (rubric limit 25 s), stopping for 0.5 s at the 1 m mark.

If you're connected by USB, Serial Monitor prints the time to the midpoint, the total time and the final wheel error.

**Fixes during the 8-minute demo window** (change the value and re-upload, about 15 s):

| Problem | Change |
|---|---|
| Stops short or long of 1 m | Position demo: `WHEEL_DIAM_MM × (actual / 1000)`. Velocity demo: `VEL_DIST_TRIM × (1000 / actual)` |
| Turn is too short or too long | Position demo: `TRACK_MM × (180 / actual°)`. Velocity demo: `VEL_TURN_TRIM × (180 / actual°)` |
| Comes back to one side of the start | Turn error: about 17 mm sideways per 1° of turn error at 1 m |
| Curves on straights | `RIGHT_TRIM` ±0.005 |
| Blocks wobble or fall | Lower `DRIVE_ACCEL` (400 → 250) and/or `DRIVE_SPEED` |
| Smooth with blocks and want it faster | Raise `DRIVE_SPEED` (≤ 0.7 × max rpm × 3.67) and `DRIVE_ACCEL` |
| Velocity demo hunts or oscillates at stops | Lower `KPOS` (4 → 2) |
| Velocity demo stops short of each target | Raise `KPOS` (4 → 6) or `CREEP_RPM` |

## How it works (for the report)

- **Trapezoidal profile.** Every move ramps up at a set acceleration, cruises, and ramps down. If a move is too short to reach cruise speed, the profile becomes a triangle.
- **Position demo.** Every 20 ms both wheels get the next point on the profile as an angle target, using `write_angle`. Each SmartMotor's position PID follows it. Because both wheels track the same moving target, they stay in sync and the robot drives straight. Before the next move, the code waits until both wheels are within 3° (about 1.8 mm) of the target.
- **Velocity demo.** The rpm command is the profile speed (feed-forward) plus `KPOS × position error`. Wheel position is estimated by integrating the measured rpm (trapezoid rule). This outer loop corrects distance and keeps the two wheels in sync.
- **Turn.** In place about the axle centre. Each wheel travels π × track × 180/360, in opposite directions.
- **Wheel geometry.** 70 mm wheel, so 1 m is 1637° of wheel rotation.
