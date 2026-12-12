# Morning report — BIOBUZZ v1 AUTO, GARDEN volley plan (12 Dec, for the 13 Dec event)

Branch `v1-stretch` (from tag `biobuzz-v1`, 8f7766e), worktree `C:\repo\FtcRobotController-v1-stretch`. Not pushed. Not run on the robot yet.

## Decision (coach, 12 Dec night)

- **INIT default = today's proven plan**: pre-loads, GARDEN sweep + 4 s corner wiggle, park. Its speeds, times and code path are unchanged.
- **○ / B in INIT selects the GARDEN VOLLEY plan**: pre-loads, GARDEN, back to the shot spot, fire the GARDEN POLLEN, park. The screen line is `Plan (Circle/B)`.
- Robustness beats points: the new plan is adaptive. If it is late at the GARDEN corner, it runs the default plan instead.

## What the code does with ○ on

1. Pre-loads as before.
2. GARDEN as before (same legs, sweep 0.15). The launcher keeps spinning.
3. At the corner it calls `AutoPlanner.stretchWiggleEndSec`:
   - **Fits:** it wiggles at most 1.5 s, less if needed, down to 0 s. The stop leaves 3 s (`STRETCH_MIN_FIRE_SEC`) at the shot spot before the volley end, minus a 0.25 s cushion. The volley ends `STRETCH_PARK_RESERVE_SEC` (1 s) before the plain park start.
   - **Doesn't fit:** the log says `STRETCH skipped: GARDEN sweep done at …`. The launcher goes off, then the 4 s wiggle and park, as the default plan.
4. Check again (`stretchFits`, the same rule): BACK TURN at 0.75 (was 0.60), intake on; SHOT SPOT at 0.45 (was 0.30). If it no longer fits, the log says `STRETCH skipped at …` and it parks.
5. Camera aim and the G417 check: a CELL in front must be in view **and UP** at the end of the aim, else the POLLEN are kept.
6. Settle 0.5 s, then wait for the flywheel (≤ 1 s). Right before the feed it needs a **new** frame of the CELL in front reading **UP**, captured after the flywheel was ready and ≤ 0.3 s old at the first pocket (≤ 0.5 s, `CellCheck.freshUp`). Otherwise the POLLEN are kept: no new frame, a DOWN frame, or the flywheel not at speed.
7. It fires with the no-pause-after-an-empty-pocket (TeleOp's, match-proven). **The volley is cut 1 s before the park start.**
8. **Pose lost during the return or the volley:** the volley stops at once and the existing pose-loss recovery runs (LEAVE back-off, stop). There is no camera-only fallback aim and no 27 s fallback deadline for the GARDEN volley.
9. Park, the same as always, ~1 s earlier than the plain park start.

The GARDEN volley never runs in these cases; the default plan runs instead:

- **No camera:** G417 can't be checked.
- **Slot A**, however early the sweep ends. INIT says `slot A: runs the DEFAULT plan`.

## Timeline model vs the logs (14–15 Nov, 35 full CELL-wall runs; 33 to slot B)

| Phase | Logs median / p90 / max | Planner model |
|---|---|---|
| Pre-loads done (FIRE done) | 8.2 / 9.6 / 11.9 s | INIT shows ~6 s (aim/fire part is a rough guess, the GARDEN check uses the real time) |
| Volley (SHOT 1 → FIRE done) | 4.2 / 6.5 / 7.1 s | — |
| Aim when the CELL is in view (leg start → CELL event) | 0.6–1.9 s; 3.5–4 s timeout when not in view | in `STRETCH_MIN_FIRE_SEC` 3 s |
| FIRE done → sweep at the wall | 6.1 / 6.8 / 8.1 s | 7.55 s |
| Corner wiggle (default) | 4.0 s | 4.0 s |
| Park B from the corner | 5.0 / 5.25 / 7.8 s (blocked) | 5.76 s |
| BACK TURN (9 Nov, at 0.60) | 1.46 s | 1.65 s at 0.75 |
| Shot spot → GARDEN TURN (same path reversed, 0.60) | 1.10 s | 1.68 s (return at 0.45) |
| Park B from the shot spot | ≈ the corner (same distances) | 6.03 s → park start 21.97 s |

The model is slower than every logged median and p90 (unit test `timeModelIsSlowerThanThe14NovLogs`), so the park start stays on the safe side. The default-plan time model and PARK_MARGIN (2 s) are unchanged.

Return-by time at the corner (slot B, park by 24): 21.97 − 1.0 (reserve) − 3.32 (return) − 3.0 = **14.65 s**. Volley end = park start **20.97 s**. The old stretch needed **13.8 s** (return 4.15 s, 4 s minimum fire) and never fitted.

## Replay on the 33 slot B logs (review round 1: scored at the real 29.7 s park-drive stop)

Round 0 (no reserve) re-scored at 29.7 s: 1 of 33 would **not** have parked (14 Nov 15:33, blocked park 7.84 s → 29.8 s). Fixed with the 1 s reserve.

Now (reserve 1.0 s, return by 14.65 s):

- **Goes back** in 17 of 33 runs; 16 skip it at the corner and run the default plan.
- **Feed time:** min 1.4, median 1.6, p90 2.9 s. This takes off the measured return legs, aim + settle + first pocket 1.9 s, and a re-check of ~0.1 s (0.5 s at most). Expect **about 1 POLLEN** (up to 3 on fast runs), and only if the CELL is UP.
- **Parked:** median **25.9 s**, p90 26.2 s, max 26.9 s. **All 33 parked by 29.7 s.** The default plan parks at 23.7 s.
- **Worst logged park** (7.84 s, blocked) from the GARDEN volley's park start: 20.97 + 7.84 = **28.8 s**, 0.9 s before the stop (test `gardenVolleyParkSurvivesTheLoggedBlock`).
- **Reserve trade-off:** 1.5 s would leave 1.4 s of slack, but the median run would no longer go back (return by 14.15 s < median sweep end 14.3 s).
- **Slot A:** never takes it (test `gardenVolleyIsSlotBOnly`).

## Risks (why it is not the default)

1. **Later park** (~26 s instead of ~24 s): a partner in the lane or a block during the park has ~3 s less to recover. The model margin (2 s + conservative estimate) is unchanged, but there is less slack in real time.
2. **Fewer POLLEN kept / collected**: the corner dwell is 0–1.5 s instead of 4 s (team, 9 Nov: 1 s did not take 4 POLLEN). The intake runs on the way back.
3. **Small volley**: ~1 POLLEN on a median run, and only about half of the runs go back. No CELL in view at the end of the aim = 3.5 s aim timeout and no shots.
4. **Return speeds 0.75 / 0.45 have never run on the robot.** The SHOT SPOT leg ends 2 in from the audience wall; an overshoot would put the intake on the wall (aim limit test covers 0.5 in closer).
5. **Skip-empty pockets in AUTO**: proven in TeleOp, new in AUTO (GARDEN volley only).
6. **Battery**: the launcher spins ~22 s instead of ~8 s. Use ≥ 12.5 V (INIT warns).

## Robot test checklist (morning, before queueing)

1. INIT with ○ OFF: screen says `Plan (Circle/B): DEFAULT …`. Run one AUTO RED slot B: it must look exactly like 14 Nov (4 s wiggle, parked ~24 s).
2. Press ○ (slot B): the screen says `GARDEN VOLLEY …` with the plan lines `GARDEN done ~14 s (0.5 s at the corner)`, `back at the shot spot ~18 s, GARDEN volley until 21 s`, and `Route check: OK`. Press □ (slot A): it must say `slot A: runs the DEFAULT plan`.
3. Run the GARDEN volley, RED slot B, HIVE at the match start, full battery. Watch:
   - the return into the shot spot (no wall touch);
   - the aim on the CELL in front;
   - POLLEN fired;
   - parked in B before 28 s.
   
   Log: `GARDEN WIGGLE … until`, the `CELL in front … UP` line, `FIRE done` and `PARK B from (…shot spot…)`.
4. Same on BLUE (mirror).
5. HIVE with our CELL **down**: the second volley must say `DOWN` / keep the POLLEN, then park.
6. Start delay 3 s with ○ on: expect `STRETCH skipped: GARDEN sweep done at …`, then the 4 s wiggle and park.
7. A partner (box) in slot A while we park in B: no contact.
8. If anything looks wrong: ○ OFF = the proven plan. No code change is needed at the event.

## Files

- `auto/AutoPlanner.java`: `SPEED_RETURN`, `SPEED_SHOT_RETURN`, `STRETCH_MIN_FIRE_SEC`, `STRETCH_DWELL_SEC`, `STRETCH_CUSHION_SEC`, `stretchReturnBySec`, `stretchWiggleEndSec`.
- `auto/BioBuzzPedroAutoBase.java`: runPlan (adaptive dwell, skip logs, camera required), skip-empty pockets for the GARDEN volley, INIT screen.
- `test/.../AutoPlannerTest.java`: 4 new tests (log-fitted model, timeline, late skip/shortening, return routes).
- `AUTO.md`, `tools/BioBuzz_AUTO_Driver_Guide.html` (the source; the PDF was **not** regenerated).
- Tests: `gradlew :TeamCode:testDebugUnitTest assembleDebug` passes: 23 result files, 230 tests, 0 failures (after review round 1).

## Review round 1 (GPT) — fixed

1. **G417:** a fresh UP frame is required right before the GARDEN feed (after the settle and the flywheel). Test: `CellCheckTest.gardenFeedNeedsAFreshUpFrame`.
2. **Pose loss:** a pose loss during the return, aim, settle or feed of the GARDEN volley stops it at once, then `afterPoseLost` runs. There is no camera-only aim and no 27 s fallback deadline for this volley.
3. **Slot A:** excluded at runtime and in the INIT preview (`stretchAllowed`). Test: `gardenVolleyIsSlotBOnly`.
4. **Replays:** scored at the 29.7 s stop, with a 1 s park reserve for the GARDEN volley plan. Test: `gardenVolleyParkSurvivesTheLoggedBlock`.

## Review round 2 (GPT) — fixed

1. **Stale frames:** the re-check frame must be **captured** after the settle + flywheel-ready moment (`AprilTagDetection.frameAcquisitionNanoTime`, now `HiveVision.Target.frameNanos`). An unread old frame from a stalled camera no longer counts. That frame must also be ≤ 0.3 s old when the first pocket starts (`CellCheck.capturedAfter` / `stillRecent`); otherwise the POLLEN are kept. A frame time "from the future" (another clock) is rejected.
2. **Pose loss mid-feed:** it is now checked right after each hold step, before the feeder can start a pocket (`GardenFeedGate`).

Tests: `CellCheckTest.gardenFeedFrameMustBeCapturedAfterTheSettleAndRecent` and `GardenFeedGateTest`. Totals: 24 result files, 233 tests, 0 failures; `assembleDebug` OK.

**Robot check:** in the GARDEN volley log, the line `CELL in front still UP right before the GARDEN feed (… frame captured x.xx s after the flywheel was ready)` must appear, and FIRE done must not say `the UP frame was … old`. If it says that every time, the camera latency is above 0.3 s: tell the programmers. The plan still fails safe (POLLEN kept, it parks).

## Review round 3 (GPT) — fixed

**Late frame stamps:** the SDK stamps a webcam frame when the callback takes it from the native buffer, so one buffered pre-settle frame could carry a time after the flywheel-ready moment. Now:

- The **first** frame stamped after that moment is discarded; a DOWN reading on it still vetoes.
- A **second, distinct** frame (newer stamp) must read UP within the 0.5 s re-check.
- That second frame must be ≤ 0.3 s old at the first pocket.
- Otherwise the POLLEN are kept (log: `no SECOND frame of the CELL in front captured after the settle`).

The code is `CellCheck.SecondFrame`; the test is `gardenFeedUsesTheSecondFrameAfterTheSettle`. Totals: 24 result files, 234 tests, 0 failures; `assembleDebug` OK. Opus confirmed that `frameAcquisitionNanoTime` is on `System.nanoTime()`.

**Robot check:** if the log often says `no SECOND frame`, the camera is below ~4 processed frames/s. The plan fails safe (it parks).
