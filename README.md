# Maze Solver Robot

The aim of this project is to implement an autonomous maze-navigation algorithm on a mBot platform. Utilizing an ultrasonic sensor, an IR sensor and an LDR with red, green and blue LEDs to form a color sensor circuit, the mBot has to drive through the maze maintaining a minimum clearance from the walls, detecting waypoint markers in the form of colored papers on the ground and executing the corresponding turns. The robot reads each colored paper to decide its next move, such as turning left, turning right, turning around, double left, double right or stopping at the end of the maze.

Details here: [Report.pdf](https://github.com/user-attachments/files/34876554/CG1111A_B02-S2-T1_Report.pdf)

Built on the Makeblock **mBot (mCore / Arduino)** platform for NUS **CG1111A** (AY2026/2027 Semester 1).

**Final result:** cleared the compulsory maze in **29.82 s** with a single wall bump.

---

## Table of Contents

- [Features](#features)
- [Hardware](#hardware)
- [Pin Assignments](#pin-assignments)
- [How It Works](#how-it-works)
- [Waypoint Colour Map](#waypoint-colour-map)
- [Circuit Design](#circuit-design)
- [Calibration](#calibration)
- [Getting Started](#getting-started)
- [Key Parameters](#key-parameters)
- [Issues and Lessons Learned](#issues-and-lessons-learned)
- [Future Improvements](#future-improvements)

---

## Features

- **Wall-centred driving:** IR sensor (left wall) and ultrasonic sensor (right wall) generate steering corrections, with the ultrasonic correction taking priority.
- **Colour waypoint detection:** an LDR with red, green and blue LEDs reads coloured paper, classified by nearest calibrated colour (squared Euclidean distance in RGB space).
- **Ambient-light-cancelled IR sensing:** each IR reading takes an emitter-off baseline and an emitter-on reading, then uses the difference ("dip") so room light cancels out.
- **Smart U-turns:** on orange, the robot compares clearance on both sides and pivots toward the side with more space.
- **EEPROM calibration:** colour references are saved to EEPROM, and an IR distance table is built with linear interpolation.
- **Victory tune:** a six-note melody plays on the buzzer at the end of the maze.

## Hardware

| Component | Purpose |
|---|---|
| mBot with mCore (Arduino) controller | Main platform, motors, buzzer, line sensor |
| Ultrasonic sensor | Right-wall distance |
| IR emitter + IR detector (LTR-301) | Left-wall proximity |
| LDR + red, green and blue LEDs | Colour sensing |
| HD74LS139P 2-to-4 decoder | Selects one of four lighting channels using two output pins |
| L293D driver | Switches the IR emitter |
| Black paper "chimney" and "skirt" | Blocks stray ambient light for consistent colour readings |

## Pin Assignments

| Peripheral | Port / Pin |
|---|---|
| Left motor / right motor | M1 / M2 |
| Ultrasonic sensor | Port 1 |
| IR detector (analogue out) | Port 3 S2 / A3 |
| LDR (analogue out) | Port 3 S1 / A2 |
| Decoder input A | Port 4 S1 / A0 |
| Decoder input B | Port 4 S2 / A1 |

**Decoder outputs:** Y0 → IR emitter (via L293D), Y1 → green LED, Y2 → blue LED, Y3 → red LED. The decoder is permanently enabled (enable pin grounded) and its outputs are active-low.

## How It Works

1. **Drive forward** at a base PWM of 240 while checking the walls.
   - IR dip > 40 → left wall too close → steer right (steering toward +55).
   - Ultrasonic distance ≤ 7 cm → right wall too close → steer left (steering = -55).
   - Neither triggered → steering returns to 0.
   - If one wheel would exceed 255 PWM, the excess is subtracted from the other wheel so the speed difference is preserved.
2. **Detect a black strip** with the line sensor, then stop and wait 150 ms.
3. **Read colour:** flash R, G and B LEDs in turn, averaging 16 LDR samples each (first sample discarded).
4. **Classify** the reading against the calibrated references and execute the assigned manoeuvre.
5. **Reset** steering and ignore the line sensor for 400 ms so the same strip isn't read twice.
6. **Finish:** on white, stop and play the victory tune.

## Waypoint Colour Map

| Colour | Action |
|---|---|
| Red | Turn 90° left |
| Green | Turn 90° right |
| Orange | U-turn (180°) toward the side with more clearance |
| Pink | Double left: turn left, drive one grid, turn left again |
| Light blue | Double right: turn right, drive one grid, turn right again |
| White | End of maze: stop and play victory tune |

## Circuit Design

**LED current limiting.** The decoder's recommended maximum output current is 8 mA, so it limits the LED circuit. Resistors were chosen to keep brightness balanced, since the red LED is dimmest:

| LED | Vf | Resistor | Current |
|---|---|---|---|
| Red | 1.9 V | 330 Ω | 7.9 mA |
| Green | 3.2 V | 390 Ω | 3.3 mA |
| Blue | 3.2 V | 560 Ω | 2.3 mA |

**IR emitter.** A 1 kΩ resistor keeps current well within the 50 mA continuous rating.

**IR detector load resistor.** A 12 kΩ load resistor balances response speed (τ = R·C, so lower R is faster) against sensitivity (ΔV = I·R, so lower R gives a smaller dip at range).

## Calibration

Calibrate with the **chimney and skirt fitted**, since stray light changes the readings.

- **Colour calibration:** send command `k` over the serial monitor. For each of the six papers (red, green, orange, pink, light blue, white), place it under the sensor and send any key. Five samples are averaged and the references are saved to EEPROM.
- **IR distance calibration:** hold a flat maze wall at 2, 3, 4, 5, 6, 8 and 10 cm from the IR sensor when prompted. Readings that don't decrease monotonically are discarded. At runtime, `irDipToCm()` linearly interpolates between calibration points.
- **Recalibrate roughly every 10 runs.** LED brightness drifts as the battery drains, which shifts colour readings.

## Getting Started

1. Assemble the mBot and build the sensor circuits per the pin assignments above.
2. Open `<sketch-name>.ino` in the Arduino IDE with the `mBot / mCore` board selected and the Makeblock library installed.
3. Upload the sketch and open the Serial Monitor.
4. Run colour calibration (`k`) and IR side-space calibration.
5. Place the robot at the maze start and press the onboard button to begin.

## Key Parameters

| Parameter | Value |
|---|---|
| Base / turn speed (PWM) | 240 |
| IR "too close" threshold | dip > 40 |
| Ultrasonic "too close" threshold | ≤ 7 cm |
| Steering correction | ±55 |
| 90° left / right turn | 339 ms / 345 ms |
| U-turn | 623 ms |
| Pink / blue forward segment | 750 ms / 720 ms |
| Black-strip ignore window | 400 ms |

## Issues and Lessons Learned

| Stage | Problem | Fix |
|---|---|---|
| Checkpoint 1 | Horizontally mounted ultrasonic made the robot too long and caused wall hits | Remounted it vertically |
| Checkpoint 1 | Overturning left, underturning right | Tuned separate left, right and U-turn durations |
| Checkpoint 2 | IR sensor read nothing | Replaced the faulty IR detector |
| Checkpoint 2 | Loose wires | Re-routed, taped and trimmed wiring |
| Checkpoint 2 | IR and ultrasonic corrections conflicted (additive) | Gave the ultrasonic correction priority |
| Checkpoint 3 | Robot too slow | Raised base speed, shortened turn and forward durations |
| Checkpoint 3 | Battery drain shifted LED brightness and colour readings | Regular recalibration; charge before runs |
| Checkpoint 3 | Turn timings off after the speed increase | Recalibrated turn durations |

**Final-run note:** in the second maze, a red waypoint was misread as orange, causing a U-turn instead of a left. The turn executed as coded, so this was a **sensing error, not a movement error**. The classifier always returns the nearest reference, and red and orange sit close together in RGB space, so small battery-related drift can tip the result.

**Key takeaway:** the closest available answer isn't necessarily a reliable one, and extra sensing should be used selectively.

## Future Improvements

- **Colour recognition:** add a match-distance threshold and a margin check between the two nearest colours, with a limited re-read when ambiguous.
- **Wall correction:** use hysteresis (separate trigger and release thresholds) and scale correction strength with clearance.
- **Movement accuracy:** replace purely time-based turns and distances with feedback (e.g. wheel encoders, if hardware allows).
- **Unreliable readings:** keep an "unknown" state for missing ultrasonic echoes instead of treating them as open space.
- **Battery compensation:** measure battery voltage and select experimentally calibrated PWM, timing and sensor parameters, or signal when recharging is needed.
