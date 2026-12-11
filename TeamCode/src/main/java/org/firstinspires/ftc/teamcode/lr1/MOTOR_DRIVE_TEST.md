# LR1 Motor + Drive Test - check sheet

First test after wiring: every mounted motor by hand, one at a time. Code: OpMode **"LR1 Motor + Drive Test (all
motors)"** (group LR1 Bench, `bench/LR1BenchMotorDrive.java`). Config: **`LR1_full.xml`** (this folder).

## 1. Set up

1. Robot **ON BLOCKS** (wheels off the floor). Battery charged (> 12.5 V).
2. Shooter pointing to the **BACK** of the robot (the turret may only turn +-90 deg from here).
3. Flywheel guards LR37L / LR37R on. Hands, wires and tools away from the wheels, rollers and flywheel.
4. Driver Station: active config = **LR1_full** (Configure Robot -> LR1_full -> Activate).
   - Not on the hub yet? Connect the laptop to the `37102-RC` Wi-Fi and ask Copilot to install the code + config.
5. Choose **LR1 Motor + Drive Test (all motors)** -> INIT. Every motor shows **ok** or **MISSING**.
   MISSING = not in the config or not plugged in (the test skips it).

## 2. Ports (config LR1_full)

| Name | Hub | Port | Motor |
|---|---|---|---|
| fl | Control Hub | motor 0 | 435 RPM, front left wheel |
| bl | Control Hub | motor 1 | 435 RPM, back left wheel |
| indexer | Control Hub | motor 2 | 1150 RPM, ramp |
| shooter | Control Hub | motor 3 | 6000 RPM, flywheel |
| fr | Expansion Hub | motor 0 | 435 RPM, front right wheel |
| br | Expansion Hub | motor 1 | 435 RPM, back right wheel |
| turret | Expansion Hub | motor 2 | 435 RPM, turret kit |
| rollers | Expansion Hub | motor 3 | 1150 RPM, intake rollers R1 / R2 |

Each motor has 2 cables: the **power** cable into the motor port and the **encoder** cable into the encoder port with
the **same number** on the **same hub**.

## 3. Buttons (gamepad 1)

| Control | Does |
|---|---|
| Left stick | drive forward / back + slide left / right (max 50 %, hold LB = 25 %) |
| Right stick left / right | turn |
| D-pad up / down / left / right | forward / back / slide left / slide right on its own (30 %) |
| hold A / B | collector rollers IN / OUT (60 %) |
| hold X / Y | indexer UP / DOWN (80 %); **X also runs the kicker** (one button feeds a ball into the flywheel) |
| LT / RT | turret one way / the other (max 25 %, +-90 deg from INIT) |
| RB | shooter on / off (60 %, auto-off after 60 s) |
| hold RIGHT stick button (press it in) | kicker servo runs alone |
| LEFT stick button (press it in) | blocker toggles BLOCK / RETRACT |
| BACK | stop everything |

The screen shows for each motor: power, encoder count, speed (t/s) and current (A), and the battery voltage.

## 4. Check sheet

Tick each line. "Encoder" = the count goes **UP** while the power is **+**. "Current" = write the amps you see.

| # | Test | Should happen | OK? | Encoder up? | Current (A) | Notes |
|---|---|---|---|---|---|---|
| 1 | D-pad UP | all 4 wheels turn so the robot would go **FORWARD** | | fl __ bl __ fr __ br __ | | |
| 2 | D-pad DOWN | all 4 wheels turn **BACKWARD** | | | | |
| 3 | D-pad LEFT | robot would **slide LEFT**: fl + br backward, fr + bl forward | | | | |
| 4 | D-pad RIGHT | robot would **slide RIGHT**: fl + br forward, fr + bl backward | | | | |
| 5 | Right stick right | robot would **turn right** (clockwise from above): left wheels forward, right wheels backward | | | | |
| 6 | Hold A | rollers pull a ball **IN** | | | | |
| 7 | Hold B | rollers push a ball **OUT** | | | | |
| 8 | Hold X | indexer moves a ball **UP** the ramp | | | | |
| 9 | Hold Y | indexer moves **DOWN** | | | | |
| 10 | RT, then LT | turret turns both ways, stops by itself at +-90 deg | | | | which way is RT? ______ |
| 11 | RB | flywheel spins up smoothly, throws **OUT** (top of the wheel toward the front) | | | | |
| 12 | RB again | flywheel coasts to a stop | | | | |
| 13 | BACK while running | everything stops at once | | | | |
| 14 | hold RIGHT stick button | kicker wheel turns so a ball would go UP into the flywheel | | - | | |
| 15 | LEFT stick button, twice | blocker pin pulls back (RETRACT), then goes back over ball 1 (BLOCK); no rubbing | | - | | adjust BLOCK / RETRACT positions? |

**Then on the floor** (blocks off, lots of room, LB held for slow): drive forward, back, slide left, slide right,
turn. The robot must go the way the stick points, without drifting or turning by itself.

## 5. If something is wrong

| Problem | Most likely | Fix |
|---|---|---|
| MISSING on the screen | name or port not in the active config | check step 1.4 and the port table |
| Motor does not move, current 0 A | power cable in the wrong port / loose | re-seat the cable in the right port |
| Motor buzzes, does not turn, current high | something jammed / belt too tight | **BACK** at once, free it by hand |
| Turns the wrong way | motor direction in the code | tell Copilot which motor: it is flipped in the code (do NOT swap wires) |
| Encoder count stays 0 or goes DOWN with + power | encoder cable missing / in another number / direction | re-plug the encoder cable into the same number; else tell Copilot |
| One slide direction wrong, forward OK | one wheel pair swapped (front / back) or a mecanum wheel on the wrong corner | check the wheel rollers make an **X** seen from above |
| Battery under 12 V | battery flat | charge it before the next test |

Write the results above and send a photo of this sheet to Copilot.
