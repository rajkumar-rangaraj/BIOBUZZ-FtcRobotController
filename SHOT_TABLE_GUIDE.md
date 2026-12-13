# Shot Table – Student Guide

OpMode: **BioBuzz Shot Table** (group *BioBuzz Test*). It measures how far we are from the CELL and lets you find the flywheel speed that scores at that distance. Each saved row goes to `/sdcard/BioBuzzLogs/shot_table.csv` (pull it with `.\tools\pull_robot_logs.ps1`). Printable version: `BioBuzz_Shot_Table_Guide.pdf` (source `tools/shot_table_guide.html`).

## Setup (INIT)

1. Put the robot at the **CELL wall start**: intake touching the wall right in front of our CELL that is UP (RED: the audience wall, BLUE: the rear wall). Same spot as AUTO "S1".
2. INIT. **B = RED, A = BLUE** (check it!). Start = **CELL wall** (D-pad LEFT/RIGHT to change).
3. **Keep the robot still** until the screen says **Pinpoint: ok**. Then press Start.

## Where to shoot from

At the CELL wall start the camera is already about **36 in** from the CELL, and the wall is behind you, so you can't back further away there.

- **Short rows, straight on:** from the start, drive **TOWARD the HIVE** for about **36, 33, 30, 27 in**.
- **Long rows (40–56 in: about 40, 44, 48, 52, 56 in):** drive back toward our alliance side, or diagonally, keeping the CELL in the camera's view. The Pinpoint stays trusted because the camera keeps correcting it.
- **Always check DIFF ≤ 3 in before saving.** The pinpoint distance is the Pinpoint pose corrected by the tags; it is only good data when it agrees with the camera. If the screen says `DIFF > 3 in: don't save`, show the camera the CELL for a moment (or go back to the start and restart) and check again.

## Each row

1. Drive to the spot, hold **X** to aim at the CELL, check **DIFF ≤ 3 in**.
2. **Y** = flywheel on. Load 5 balls, hold **RB** to fire.
3. After each ball press **LB + D-pad**: **RIGHT = IN, DOWN = SHORT, UP = LONG, LEFT = SIDE**. It buzzes once per label.
4. Adjust the speed (D-pad UP/DOWN = ±25, RIGHT/LEFT = ±10) until **about 4 of 5 go IN**. When you change the speed, **clear the row (LB + X)** and shoot 5 again. Saving is refused if the row was shot at two speeds.
5. **Share / Back = SAVE** the row (buzzes twice; the counts start again). It saves the speed the row was shot at. It refuses a row with no counts.

Other buttons: **B** (hold) = unjam, **right / left trigger** = intake in / out.

The screen shows the pinpoint and camera distances and their DIFF, the speed (target / actual, READY), what the current table says at this distance (**Table now**), the battery, this row's counts (and **ROW SPEED** if the speed now differs from the row's), and the last 8 saved rows.
