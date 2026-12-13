# Shot Table – Student Guide

OpMode: **BioBuzz Shot Table** (group *BioBuzz Test*). It measures how far we are from the CELL and lets you find the flywheel speed that scores at that distance. Each saved row goes to `/sdcard/BioBuzzLogs/shot_table.csv` (pull it with `.\tools\pull_robot_logs.ps1`).

## Setup (INIT)

1. Put the robot at the **CELL wall start** (intake touching the wall, right in front of our CELL that is UP – same as AUTO "S1").
2. INIT. **B = RED, A = BLUE** (check it!). Start = **CELL wall** (D-pad LEFT/RIGHT to change).
3. **Keep the robot still** until the screen says **Pinpoint: ok**. Then press Start.

## Collect

Shoot from **~30, 34, 38, 42, 46, 50, 56 in**, straight in front of the CELL: start close and **back away** for each row.

For each distance:
1. Drive there, hold **X** to aim at the CELL. Check **DIFF** on the screen: **if it says `DIFF > 3 in: don't save`, don't save** (show the camera the CELL, or drive back to the start and restart).
2. **Y** = flywheel on. Load 5 balls, hold **RB** to fire.
3. After each ball press **LB + D-pad**: **RIGHT = IN, DOWN = SHORT, UP = LONG, LEFT = SIDE**. It buzzes once per label.
4. Change the speed (D-pad UP/DOWN = ±25, RIGHT/LEFT = ±10) and shoot again until **about 4 of 5 go IN**. Clear the row (**LB + X**) when you change the speed.
5. **Share / Back = SAVE** the row (buzzes twice; the counts start again). It refuses to save a row with no counts.

Other buttons: **B** (hold) = unjam, **right / left trigger** = intake in / out.

The screen shows the pinpoint and camera distances, the speed (target / actual, READY), what the current table says at this distance (**Table now**), the battery, this row's counts and the last 8 saved rows.
