# BioBuzz TeleOp PP – Driver Guide

The new TeleOp. It knows where the robot is on the field, so it **aims by itself** and **fires all your balls while you hold RB**.

If anything feels wrong, switch back to the old **BioBuzz TeleOp**. Nothing in it has changed.

---

## 1. Pick a start spot

Before INIT, put the robot in **one** of these places. It's easiest to use **CELL wall**.

```
              REAR wall
     +---------------------------+
     |                           |
 RED |                           | BLUE
 wall|  ALLIANCE      [HIVE]     | wall
     |   wall                    |
     |  (start)                  |
     |                           |
     |          [CELL wall start]|
     +---------------------------+
            AUDIENCE wall
         (the spectators' side)
```
*(The picture is for RED. For BLUE, turn everything around: use the REAR wall instead of the AUDIENCE wall.)*

| Start | Where to put the robot |
|---|---|
| **CELL wall** ⭐ | **Intake touching the audience wall** (BLUE: the rear wall), **right in front of our CELL that is UP**. The camera looks straight at that CELL. It's the same spot as the AUTO start "S1". |
| **ALLIANCE wall** | **Intake touching our own driver-station wall**, in the **middle of that wall**, between the FLOWER and the LOADING ZONE. It's the same spot as the AUTO start "S2". |
| **CAMERA** | **Anywhere**, but the **intake must point AWAY from you**, straight toward the far wall. The robot finds itself the first time the camera sees our CELL. |
| **AUTO** | Only after AUTO has run. Don't move the robot; just INIT the TeleOp. |

---

## 2. INIT: set it up (robot must stay still)

| Press | What it does |
|---|---|
| **B (Circle)** | RED alliance |
| **A (Cross)** | BLUE alliance |
| **D-pad LEFT / RIGHT** | Choose the start spot from step 1 |
| **Back (Share)** | Turn the log ON. **Always ON in practice.** |

Check the screen:

- **Alliance** is correct
- **Start** matches where the robot really is
- **Pinpoint: ok** (if it says *calibrating*, wait and **don't touch the robot**)

Then press **START**.

---

## 3. Driving

| Button | What it does |
|---|---|
| **Left stick** | Drive |
| **Right stick** | Turn. **Always wins** over the auto aim. |
| **LB (hold)** | Slow, careful driving |
| **Right trigger / Left trigger** | Intake IN / OUT |
| **RB – HOLD** 🔥 | **FIRE only:** while you hold it, it fires (every ball, when aimed). It does **not** turn the robot: hold **X** to aim. With the flywheel off (Y), RB spins it up first. **Let go = it stops at once.** (12 Dec night; `PP_FIRE_ON_HOLD = false` = the old tap-once volley, `PP_RB_AIMS = true` = RB aims too.) |
| **X (hold)** | **Aim:** turns to the CELL (and drives to the SHOT SPOT if one is saved). No firing, and it does **not** spin the flywheel (Y does). |
| **B (hold)** | Unjam the windmill, and stop firing (let go of RB, then hold it again) |
| **Y** | **Flywheel on/off** (12 Dec night, like Shot Table). **ON at the start**: it runs at the shot speed all the time, so it is ready when you fire. Off: it stops (RB still spins it up and fires once it is ready). The screen shows `Flywheel ON (Y)` / `off (Y)`. |
| **A** | Flower arm out / in |
| **D-pad UP / DOWN** | Far / near shot speed (only if the auto speed is wrong) |
| **Options (tap)** | "The intake points away from me **now**". Use it after a big crash if driving feels wrong. |
| **Back (Share)** | Save the **SHOT SPOT** (distance + speed) while our CELL is in view **and seen UP**. It saves the **Pinpoint** distance when the screen says **PINPOINT + tags**, else the camera distance. Back at the spot (hold X / RB), it uses the **saved speed**. This spot is **separate** from the old TeleOp's spot (the old one is never changed; PP uses it only until you save your own). No PP spot with a Pinpoint distance exists yet on any robot (the build that could save one was never installed). |

### Where the shot speed comes from
- **PINPOINT + tags:** the robot uses **its own position (Pinpoint)** for the distance and the aim. The camera only **corrects** the position when it sees a CELL. The **Target** line says `… in (pose)`.
- **No trusted position** (Pinpoint failed or jumped, or not placed yet): it uses the **camera**, like the old TeleOp. The **Target** line says `… in (camera (fallback))`. It never aims or fires at a CELL it has seen **DOWN**.
- **Pinpoint and camera disagree** by more than 6 in (the robot was pushed): it uses the **camera** until they agree within 3 in for 3 camera frames. If the camera loses the CELL for more than 0.5 s meanwhile, balls are held for at most 2 s more (then it uses the Pinpoint again); a D-pad UP/DOWN speed fires anyway. The check is skipped while the robot moves or turns fast. *After the final review (not reviewed):* the camera is compared with the Pinpoint alone (no camera correction), and after the 2 s the automatic SHOT SPOT drive stays stopped until the camera agrees for 3 frames, or you drive by hand / let go of X. The **Target** line says `(camera (pose/camera disagree))`.
- The speed (trim included) doesn't change while a ball is being fed; between balls it may, and the next ball waits for the flywheel. Letting go of RB stops the windmill at once. *(Continuous fire: the speed is held while the windmill turns.)*

### How to shoot
1. Drive to your shooting spot (**30–50 in from the CELL**).
2. **Stop moving.**
3. **Hold X** to aim (the robot turns to the CELL), and **hold RB** to fire until the robot is empty. Keep the flywheel ON (Y).
4. The controller buzzes when firing starts, and buzzes twice when the robot is empty: **let go of RB**. Letting go earlier stops at once.
5. Drive away and get more balls.

**Keep holding RB:** it fires every ball while held, each when aimed. After a stop while you still hold it (empty, B, jam), let go and hold it again.

**12 Dec (coach): continuous fire + drive.** Both TeleOps (PP and BioBuzz TeleOp, RB held): once the flywheel is ready the windmill **turns non-stop** (no stop at every pocket, no wait between balls). **12 Dec night (team: too fast, stopped at times):** it turns at `CONTINUOUS_FIRE_POWER` 0.30 (not the Tune feed power), and the aim gate only holds the **start** of a burst: once it turns it no longer stops when the camera loses the CELL for a moment. A stuck windmill (0.4 s) backs off by itself and goes on. The volley / RB release stops the windmill **at once** (not at the next pocket). Driving: **moving + turning together now both happen** (turning no longer slows the drive; at full stick the turn is cut, never below half). To go back to the old behaviour: `CONTINUOUS_FIRE = false` / `DRIVE_TRANSLATION_FIRST = false` in BioBuzzConstants.

---

## 4. What the screen tells you

| Screen says | Meaning | What to do |
|---|---|---|
| **PINPOINT + tags** | ✅ Everything works | Nothing |
| **camera aim (position not known yet)** | Robot doesn't know where it is yet | Point the **back of the robot (camera) at our CELL** for a moment |
| **CAMERA ONLY** | Pinpoint failed. It still aims, using the camera. | Keep playing; tell the programmers after the match |
| **BALL HELD: aim … deg off** | Waiting to be aimed | Wait; it fires by itself |
| **BALL HELD: driver turning** | You are turning | Let go of the right stick |
| **BALL HELD: camera says …** | The camera and the robot disagree | Wait 2 s; it fires anyway if it's close |
| **Target: … in (camera (fallback))** | No trusted position: speed from the camera | Show the camera our CELL; it goes back to `(pose)` |
| **BALL HELD: DOWN CELL seen: holding** | It saw only a DOWN CELL, or the CELL it aims at is DOWN; it holds even after the CELL leaves the view | Turn the camera to our UP CELL |
| **BALL HELD: range disputed: holding** | Pinpoint and camera disagree and the camera lost the CELL | Show the camera our CELL again, wait 2 s, or pick a D-pad speed |
| **SHOT SPOT: spot drive stopped: no range** | No fresh distance: the robot won't drive to the spot on an old reading | Show the camera our CELL, or drive yourself |
| **SHOT SPOT: spot saved with camera …** | The spot was saved with the other distance source | Save it again (**Back**) at the spot |

---

## 5. If something goes wrong

| Problem | Fix |
|---|---|
| Robot aims at the wrong place | Tap **Options** with the intake pointing away from you, then show the camera our CELL |
| Balls stuck | Hold **B**, then let go of RB and hold **RB** again |
| Nothing fires | Look at the screen line **BALL HELD** and do what it says |
| Still bad | **Switch to the old BioBuzz TeleOp** |

---

## 6. Practice checklist (first time only)

Tick each one:

- [ ] **Start: CELL wall.** Drive around, come back to the start spot. The screen numbers (x, y) are the same as at the start.
- [ ] **Start: CAMERA.** Show the camera our CELL. The screen changes to **PINPOINT + tags**.
- [ ] **Hold X** while the CELL is **behind you** (camera can't see it). The robot turns to it by itself.
- [ ] **Hold X**, and someone **pushes** the robot. It turns back.
- [ ] **3 balls, hold RB.** All 3 go, and it buzzes twice at the end. Let go mid-volley: it stops at once.
- [ ] **Distance check:** at your shooting spots, the **Target** distance `(pose)` should match a tape measure from the camera to the CELL (within ~2 in). If not, tell the programmers (camera / CELL positions in PpConstants).
- [ ] **Save the SHOT SPOT again (Back)** with this TeleOp: a spot saved before (camera distance) can be a few inches off the Pinpoint distance.
- [ ] **Shoot 40 balls with the old TeleOp and 40 with the new one**, from the same spots. A helper writes down IN / SHORT / LONG / SIDE for each ball.
- [ ] After practice, **pull the logs** (`.\tools\pull_robot_logs.ps1`) and send them to the programmers.
