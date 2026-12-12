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
   - **Fits:** it wiggles at most 1.5 s, less if needed, down to 0 s. The stop leaves 3 s (`STRETCH_MIN_FIRE_SEC`) at the shot spot before the park start, minus a 0.25 s cushion.
   - **Doesn't fit:** the log says `STRETCH skipped: GARDEN sweep done at …`. The launcher goes off, then the 4 s wiggle and park, as the default plan.
4. Check again (`fits`, as before): BACK TURN at 0.75 (was 0.60), intake on; SHOT SPOT at 0.45 (was 0.30). If it no longer fits, the log says `STRETCH skipped at …` and it parks.
5. Camera aim and the G417 check: a CELL in front must be in view **and UP** at the end of the aim, else the POLLEN are kept. Then it fires with the no-pause-after-an-empty-pocket (TeleOp's, match-proven). **The volley is cut at the park start.**
6. Park, the same as always.

No camera at INIT: no GARDEN volley (G417 can't be checked). The default plan runs.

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

Return-by time at the corner (slot B, park by 24): 21.97 − 3.32 (return) − 3.0 = **15.64 s**. The old stretch needed **13.8 s** (return 4.15 s, 4 s minimum fire) and never fitted.

## Replay on the 33 slot B logs (`gardenVolleyTimelineOnTheLoggedTimes` uses the medians)

- **Goes back** in 28 of 33 runs; 5 runs (sweep end > 15.64 s) skip it and run the default plan.
- **Corner dwell:** 0–1.5 s (1.5 s in 14 runs).
- **Feed time** before the park start: min 1.6, median 1.8, p90 4.0 s. Expect **about 1–2 POLLEN** (pocket ~0.45 s, ~1 s per ball), up to 4 on fast runs. Only if the CELL is UP.
- **Parked:** median **27.0 s**, p90 27.2 s. The default plan parks at 23.7 s. Worst replay: 29.8 s, from the run that was blocked on the park for ~3 s (14 Nov 15:33).
- Slot A: the park takes ~10 s, so the GARDEN volley never fits. Slot A always runs the default plan (tested).

## Risks (why it is not the default)

1. **Later park** (~27 s instead of ~24 s): a partner in the lane or a block during the park has ~3 s less to recover. The model margin (2 s + conservative estimate) is unchanged, but there is less slack in real time.
2. **Fewer POLLEN kept / collected**: the corner dwell is 0–1.5 s instead of 4 s (team, 9 Nov: 1 s did not take 4 POLLEN). The intake runs on the way back.
3. **Small volley**: ~2 POLLEN on a median run. No CELL in view at the end of the aim = 3.5 s aim timeout and no shots.
4. **Return speeds 0.75 / 0.45 have never run on the robot.** The SHOT SPOT leg ends 2 in from the audience wall; an overshoot would put the intake on the wall (aim limit test covers 0.5 in closer).
5. **Skip-empty pockets in AUTO**: proven in TeleOp, new in AUTO (GARDEN volley only).
6. **Battery**: the launcher spins ~22 s instead of ~8 s. Use ≥ 12.5 V (INIT warns).

## Robot test checklist (morning, before queueing)

1. INIT with ○ OFF: screen says `Plan (Circle/B): DEFAULT …`. Run one AUTO RED slot B: it must look exactly like 14 Nov (4 s wiggle, parked ~24 s).
2. Press ○: the screen says `GARDEN VOLLEY …` with the plan lines `GARDEN done ~15 s (1.5 s at the corner)`, `back at the shot spot ~19 s, GARDEN volley until 22 s`, and `Route check: OK`.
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
- Tests: `gradlew :TeamCode:testDebugUnitTest assembleDebug` passes: 23 result files, 227 tests, 0 failures.
