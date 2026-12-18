# Barkhan's Pathing

Easy-to-use advanced path following for mobile robots — **mecanum** and **tank** —
with a **tuning website served by the robot itself**. You upload one sketch, then set up,
tune, test and drive the robot from your phone or laptop without editing code.
In code the library is called **BarkhanPath**.

The follower and the tuning procedure are a C++ port of **Pedro Pathing 3**
(the Foresight algorithm, its power allocator, the localizers and the AutoTune
steps), converted to meters, plus support for tank drives, which Pedro doesn't have.

> Version 0.2: ESP32 family (ESP32, S3, C3…). Tested in a physics simulation and
> compiled for ESP32/S3/C3 — **not yet tested on a real robot**.
>
> Paper: [Barkhan's Pathing: Easy-to-Use Advanced Path Following, Built on Pedro Pathing 3](https://docs.google.com/document/d/1tY_OdmpPPOETbH5mbpw2amS5k_U0z0b7VQBD1ARoMas)

## What it does

- **Localizers:** drive-motor encoders (tank), two odometry pods + IMU, three pods,
  three pods + IMU. IMUs: BNO055, MPU6050.
- **Drivetrains:** tank (2 or 4 motors), mecanum.
- **Paths:** Bézier curves of any degree and lines, chained, with Pedro's heading modes:
  tangent, reverse tangent, constant, linear, facing a point, piecewise. Plus Hold.
- **Foresight:** predicts where the robot would stop if it braked now, keeps that
  predicted pose on the path, and coasts/brakes so it stops exactly at the end.
- **Tuning website:** Drive, Setup, Tune (Drivetrain → Localizer → Foresight),
  Tests (Odometry, Line, Curve, Interpolation, Hold), a path editor with code export,
  and every constant editable. Results are saved on the robot — no code to paste.

## Install (Arduino IDE)

1. Boards Manager → **esp32** by Espressif (3.x).
2. Library Manager → **ArduinoJson**, **ESP Async WebServer** and **Async TCP** (ESP32Async).
3. On this page: *Code → Download ZIP*, then in Arduino *Sketch → Include Library → Add .ZIP Library…*.
4. *File → Examples → BarkhanPath → Robot*, upload.
5. Firmware is ~1.2 MB. On an **ESP32-C3** choose *Tools → Partition Scheme →
   Huge APP* so there's room for your own code.

## First run

1. Join WiFi **BarkhanPath** (password `pathing123`), open **http://192.168.4.1**.
2. **Setup:** drivetrain, motor driver and pins, localizer and encoder pins, IMU and its
   SDA/SCL pins → *Save & reboot*. Keep “slow decay” on (see below).
3. **Tune → Drivetrain:** hold *Spin* for each motor; mark the ones that turn backwards;
   *Save directions & reboot*.
4. **Tune → Localizer:** push the robot forward a measured distance, push it left (mecanum),
   spin it counter-clockwise, then run the odometry test.
5. **Tune → Foresight:** the robot runs the 10 Pedro 3 steps by itself (6 on a tank):
   max velocities, natural deceleration, heading braking, heading kP, forward/strafe
   braking, translational gains. Give it ~1.5 m of room.

   Every tuning result and constant you change is saved to the robot's flash right away,
   so it is still there after the robot is turned off and on.
6. **Tests**, then draw your own paths on **Paths**.

### Motor drivers and braking

Foresight slows the robot by asking for *less* power than its current speed, which only
brakes if the driver shorts the motor between PWM pulses ("slow decay"). With slow decay
on, the library drives IN1/IN2 with PWM while EN stays high, which works on TB6612,
L298N, L293D, DRV8833, BTS7960 and MX1508. It needs two PWM channels per motor
(a C3 with four motors falls back automatically).

| Setting | Pins | Drivers |
|---|---|---|
| PWM + DIR | PWM, DIR | Cytron MD10C, DRV8871 boards |
| EN + IN1 + IN2 | EN, IN1, IN2 | TB6612FNG, L298N (EN wired), L293D |
| Two PWM pins | IN1, IN2 | DRV8833, BTS7960, MX1508, L298N with EN jumper |

Pods with many counts per turn use the ESP32's hardware pulse counters (not on C3).

## Code

```cpp
#include <BarkhanPath.h>
BarkhanPath robot;

void setup() {
  robot.begin();
  robot.setPose(0, 0, 0);                                   // meters, degrees

  bp::Path p = bp::chain({
      bp::curve({{0, 0}, {0.6, 0}, {0.6, 0.5}, {1.2, 0.5}}),  // cubic Bezier
      bp::line({1.2, 0.5}, {1.8, 0.5}),
  }).linear(0, 90);                                         // mecanum: turn 0 -> 90 on the way
  robot.follow(p);
  robot.waitUntilDone();

  robot.turnTo(180);       robot.waitUntilDone();
  robot.goTo(0, 0);        robot.waitUntilDone();
}
void loop() { robot.update(); }
```

Heading options: `.tangent()`, `.reverseTangent()` (drive backwards), `.constant(deg)`,
`.linear(fromDeg, toDeg)`, `.facing({x, y})`,
`.piecewise({{0.5, bp::HeadingRule::tangent()}, {1.0, bp::HeadingRule::constant(0)}})`.
A tank always uses tangent or reverse tangent. Also: `hold(x, y, deg)`, `goTo(x, y, deg)`,
`drive(forward, strafe, turn)`, `stop()`, `pose()`, `isBusy()`.
Coordinates: x forward from the start pose, y left, angles counter-clockwise.

## Two followers for tank robots

Tank robots can use either follower. Turn on `useL1` on the website (or set
`robot.config().fs.useL1 = true`) to switch from Foresight to L1 guidance
([Park, Deyst & How, 2004](https://doi.org/10.2514/6.2004-4900)):

- **Steering**: aim at the point on the path `l1Distance` ahead and turn at
  `omega = 2 V sin(eta) / L1`, where `eta` is the angle between the direction of travel
  and the line to that point. One setting, with fixed damping (0.707).
  Keep `l1Distance` under twice the radius of the tightest curve.
- **Speed**: `v = min(v_max, sqrt(2 a_brake s))`, where `s` is the distance left. Uses the
  measured `natFwdDecel` unless `l1BrakeDecel` is set.

`make run` in `extras/sim` drives both followers over the same paths, also with a
starting offset, a 20% weaker battery and a grippier floor, and prints the results.
The simulator has no wheel slip or sensor noise, so real-robot results will differ.

## Inside

```
src/core/        board-independent C++
  Path           Bezier curves, chains, heading interpolation
  Localizer      encoders / pods / IMU -> pose and velocity (pose exponential)
  Drivetrain     mecanum and tank mixing, power scaling
  Foresight      the main follower (ported from Pedro Pathing 3)
  L1             second follower for tank robots: L1 guidance + braking-limited speed
  Robot          modes: follow, hold, manual, idle, tuning steps
  Tuning         the auto-tune steps and tests
  Protocol       JSON messages for the website
src/platform/esp32/   motors, encoders (PCNT / interrupts), IMU, WiFi + web server
src/web/WebUi.h  the website, served by the robot as written
extras/sim/      physics simulator + tests; try the website without a robot
```

New boards only need a new `src/platform/<board>/` folder.

### Try it without a robot

```
cd extras/sim
make run                               # simulated tuning + path tests (mecanum and tank)
make sim_server && pip install aiohttp
python3 sim_bridge.py                  # then open http://localhost:8080
```

## Roadmap

Pico W / Uno R4 WiFi, STM32 and Uno over USB or an ESP bridge, swerve, BNO085 / ICM-20948,
encoder-only mecanum.

## Credits

Written by Ibrohim Salomov. Follower, power allocation, localizer math and tuning
procedures are derived from [Pedro Pathing](https://github.com/Pedro-Pathing/PedroPathing),
Copyright (c) 2026 Pedro Pathing, BSD 3-Clause License — see `LICENSE-PEDRO`.
