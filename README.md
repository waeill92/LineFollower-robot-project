# Line-Follower Robot – ENIS RoboCup

An Arduino-based line-following robot built for the **ENIS RoboCup** competition, combining a 5-sensor IR array, a PID-controlled steering algorithm, and a finite-state machine to navigate a track that includes straight line segments, a hexagon-shaped obstacle/loop, and other course-specific challenges.

Built by a team of three, from sensor integration to navigation-algorithm tuning, through iterative testing to get the robot competition-ready.

## Overview

The robot uses a 5-point IR sensor array to detect a line on the track surface and a differential two-motor drivetrain to follow it. Rather than a single fixed follow-loop, the behavior is organized as a **state machine** (`Robot_States` enum) so the robot can react differently to specific track features it encounters (e.g. switching strategy when it reaches the hexagon section), instead of relying on one-size-fits-all line following for the whole course.

## Hardware

- **Microcontroller:** Arduino (Uno-compatible digital I/O + PWM pins)
- **Line sensors:** 5x IR sensors — extreme-left (`LL`), left (`L`), mid (`M`), right (`R`), extreme-right (`RR`)
- **Motor driver:** 2x DC motors driven through a dual H-bridge style driver (direction pins + PWM speed pin per motor)
- **Status indicator:** 1x LED

### Pin Mapping

| Signal | Pin | Role |
|---|---|---|
| `LL` | 7 | Extreme-left IR sensor |
| `L` | 3 | Left IR sensor |
| `M` | 4 | Mid IR sensor |
| `R` | 5 | Right IR sensor |
| `RR` | 2 | Extreme-right IR sensor |
| `LED` | 8 | Status LED |
| `RF` / `RB` | 9 / 10 | Right motor forward / backward direction |
| `RP` | 6 | Right motor PWM (speed) |
| `LF` / `LB` | 13 / 12 | Left motor forward / backward direction |
| `LP` | 11 | Left motor PWM (speed) |

## Software Architecture

### Motor control

Low-level helpers drive each motor through its direction pins and a PWM speed pin:

- `rotate_motor_forward(pin1, pin2, pin_PWM, speed)` / `rotate_motor_backward(...)` — set a single motor's direction and speed
- `motor_forward()`, `motor_backward()`, `motor_left()`, `motor_right()`, `motor_stop()` — combine both motors into whole-robot movements

### Line sensing & PID follow

- `readIR()` reads all 5 sensors; `ir3()` reads and packs the 3 central sensors (L, M, R) into a single ternary-encoded value used to detect the line position relative to the robot.
- `PID(KP, KI, KD, speed)` — PID line-following tuned for a **black line on a light surface**, computing a steering correction from the sensor pattern and applying differential speeds to each motor.
- `PIDwhite(KP, KI, KD)` — a second PID variant tuned for the inverse case, a **white line on a dark surface**.
- `Blackfollower1()/2()` and `WhiteFollower1()` wrap the PID controllers with specific gain/speed presets used by different states.

### State machine

The robot's behavior is driven by a `Robot_States` enum and a `switch` on `ROBOT_CurrentState_en`, updated on a periodic ~5 ms tick in `loop()`. Implemented/active states include:

- `botIdle1` — initial startup, drives forward until the line is detected by both outer sensors
- `bfollower1` — standard black-line PID following until the hexagon marker pattern is detected
- `fHexagone` — forward hexagon-section handling: stops, pivots, and counts line-edge transitions via `calcul_compteur()` before resuming line following
- `bHexagone` — hexagon exit handling, then transitions to `stop`
- `stop` — halts both motors

Several additional states (`discontinued`, `corner`, `circle`, `wfollower`, `triangle`, etc.) are present in the source as **work-in-progress / experimental code**, commented out — they sketch out handling for a discontinued line, corners with a timeout-based turn, and a white-line section, left in place from development and tuning during the competition prep.

## Building & Uploading

1. Open `robocup.ino` in the **Arduino IDE** (or PlatformIO).
2. Select the appropriate board (Arduino Uno or compatible) and serial port.
3. Wire the 5 IR sensors and the dual-motor driver according to the pin mapping above.
4. Upload the sketch. `Serial.begin(9600)` is available for debugging over the serial monitor.
5. Tune the `PID()` / `PIDwhite()` gain arguments (`KP`, `KI`, `KD`) and base speeds per state to match your track's line contrast and robot weight/motor characteristics.

## Team

Built for the ENIS RoboCup competition by:
- Wael Chaabi
- Ahmed Mami
- Ghassen Sahli
