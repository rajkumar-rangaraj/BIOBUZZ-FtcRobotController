# Morning report, 11 Dec (overnight work for the 13 Dec event)

Robot LR1, team 37102. The robot was off: nothing was installed, pushed or merged into `driver-map`.

## Summary

- **Gate hang fixed everywhere.** The indexer now counts as still below **45 ticks/s** in every OpMode (it was 20).
  A parked encoder reads -20 / 0 / +20, so the old test never passed. Every CLOSING now has a **1.0 s cap**, after
  which the gate locks anyway and the screen says why. This covers RED/BLUE, MANUAL, AUTO and the crash shutdown.
- **MANUAL: hold-to-shoot, based on ShootRig.** Hold RB with the flywheel on: the gate unlocks at once. The indexer
  (**0.9**) and kicker start **0.12 s later** (the lock's travel, review round 1) and once the flywheel is at speed.
  Release RB, B, a fault or the flywheel going off: the indexer and kicker stop at once, and the gate **locks once a
  new indexer reading is still (< 45 t/s) and the kicker has coasted 0.10 s, or 0.15 s after the stop at most**. The kicker never runs while the gate
  is locked.
- **RED/BLUE:** only the 45 t/s threshold and the 1 s cap were changed. Hold-to-shoot for RED/BLUE is a written
  proposal (section 4) for the team to decide.
- **AUTO:** only the threshold and the cap. The shooting AUTO stays `@Disabled`.
- **Loop time:** measured on the sims only. No code change (section 5).
- **OpMode list:** 33 more OpModes hidden with `@Disabled` (36 hidden in all, no code deleted). 26 are kept, including
  the 3 new FLOWER OpModes. Lists are in section 6 and in
  README_LR1.md.
- **Tests (final, after merging auto-scoop):** **914 unit tests, 0 failures**, 120 result files. `assembleDebug`
  succeeded.
- **auto-scoop merged** (FLOWER collect AUTO + "LR1 Scoop Flower"). It merged cleanly with no conflicts. See section 11.
- **Review round 1 (01:24):** 4 items fixed in ddfaceb. See section 8.
- **Review round 2 (01:36):** 4 items fixed. See section 9.
- **Review round 3 (01:45):** 1 item fixed. See section 10.

## 1. Branch and commits

Branch **`event-13dec`** (from `shoot-web`, with `driver-map` merged in). Not pushed.

| Commit | What |
|---|---|
| 083244b | Add overnight plan for 13 Dec event |
| af9c049 | Merge branch 'driver-map' (brings 80e5e89 + 72b2e6c, LR1 Turret Swing 90) |
| 24723e6 | Still threshold 45 t/s + 1 s CLOSING cap in every gate (task 2) |
| f0764e4 | MANUAL: hold-to-shoot as ShootRig, feed 0.9, kicker only while shooting (tasks 3 + 4) |
| ec291d5 | Loop time: count the hub commands per loop on the sims (task 7, measure only) |
| d5b81ec | Cleanup: LOCK 85 comments, README (hold-to-shoot, kicker, still 45, caps) (task 8) |
| 8b23e7d | OpMode list cleanup: hide BIOBUZZ / old v1 and finished LR1 benches (task 9) |
| adb11a1 | Morning report |
| ddfaceb | Review round 1: MANUAL open delay + lock once still, forced-close fault, bench kicker interlock |
| 559285c | Morning report: review round 1 |
| e26a473 | Review round 2: open delay from the first real unlock, kicker coast, forced-close on every timeout |
| 313a769 | Review round 3: kicker coast from the first zero write (fresh clock) |
| 7a87b21 | Merge branch 'auto-scoop' into event-13dec (HEAD 4a9fcaa, 24 commits, no conflicts) |
| (next) | Merge follow-up: FLOWER pack rule at 45 t/s, OpMode list, report |

What changed, by task:

- **Task 2: still threshold and caps.** New constants: `LR1Config.INDEXER_STILL_TPS = 45`,
  `TeleOpConfig.idxStillTicksPerS = 45` and `LR1Config.GATE_CLOSING_CAP_S = 1.0`. They are used in:
  - `DriverMapLogic`: idxMoving, lastIdxFwdT, fresh forward readings, and the store pack rule.
  - `ManualLogic`: feedMoving and the pack rule.
  - `LR1AutoBase.indexerStill` and `ShootControl`.
  - `LR1Hardware.blockWhenFeedStill`.

  The value stays at 20 in three places:
  - MotorGuard (stall detection).
  - The back-off direction tests.
  - The RED/BLUE pack rule while the gate is **open**. With 45 there, a slow indexer spin-up after each ball read as
    a stall and rested the feed. In the sim a slow indexer fired only 1 of 3 balls. I decided to keep 20 there.

  The 1 s cap is in `DriverMapLogic` CLOSING, `ManualFeed` CLOSING (it used to only warn "held open") and
  `BlockerSequence` CLOSING. Each one shows or logs the reason.
- **Tasks 3 and 4: MANUAL.** See the summary. The flywheel sag rule is **kept**: the feed pauses below 85 % of the
  preset and starts again at 90 %. It does not fight hold-to-shoot: the gate stays open while it waits. On the
  robot a 4-ball volley sagged to about 56 %, so the last balls wait about 1 s for the speed (more accurate, a bit
  slower). To turn the pause off, set `ManualLogic.FEED_HOLD_FRACTION` to 0.
  - Removed from MANUAL: RB TAP SHOOT ALL, STACK EMPTY by travel, the 1.5 s no-ball fallback, the 8 s cap, and
    "RB again = stop". LB (pause), B (stop + flywheel off) and all fault paths still work.
  - The README button map, the INIT help lines, the "Last button" texts and the telemetry are updated.
- **Task 6: AUTO.** Only task 2 applied. The shooting AUTO stays `@Disabled`.
- **Task 8: cleanup.** The LR1Config javadoc now says LOCK 85 (it said 70). The BL0 comment says 85 (it said 65).
  The README covers the LOCK value, the kicker reverse, "kicker only while shooting", the 45 threshold and the caps.

## 2. Test results

`.\gradlew.bat -q :TeamCode:testDebugUnitTest assembleDebug`: **914 tests, 0 failures, 0 errors** (120 result
files), the final run after merging auto-scoop. The APK built (`TeamCode-debug.apk`). The baseline before the work was 858 tests, 0 failures. MANUAL lost the
tests for the removed tap-volley features, and new tests were added.

New or changed tests:
- **±20 noise and cap cases** in `DriverMapLogicTest`, `ManualFeedTest`, `ManualLogicTest`, `BlockerSequenceTest`
  and `StillWaitTest`. Each noise case shows the gate reaching CLOSED, IDLE or BLOCKED, or the store pack rule
  resting.
- **MANUAL hold-to-shoot** cases in `ManualLogicTest`, `ManualFeedTest` and `ManualSimTest`.
- **Round tests adjusted:**
  - Rounds 33, 35 and 37: their "forward blip" speeds of 30 t/s are raised to 60, so a blip is still motion above
    the new 45 threshold.
  - Round 21: every tap now starts on an open gate. With the faster close, an RB press on a CLOSED gate stored while
    the volley waited, which is a real "maybe loaded" and not the roller-lag effect that test checks.

**Full simulation, all passing:**

| Sim | Tests | Result / numbers |
|---|---|---|
| ManualSimTest (MANUAL on SimRobot) | 5 | Hold at speed: press to feed **0.14 s** (0.12 s open delay), 4 balls out 0.42 s after the feed starts, press to ball 4 **0.56 s**. Held before speed: feed starts at 0.96 s, ball 4 at 1.38 s. Ball 1 stays behind the locked gate (kicker off). Release, B, a fault or a dead shooter: feed 0 at once, lock once still or within 0.15 s. |
| DriverMapSimTest (RED/BLUE) | 11 | pass (incl. shoot while sliding, both alliances) |
| DriverMapShootAllTest | 10 | pass |
| DriverMapPedroAimTest | 3 | pass |
| DriverMapRound2..38 (36 classes) | 145 | pass |
| DriverMapLogicTest | 40 | pass (3 new: ±20 noise closes on time, 1 s cap, store on a noisy packed stack rests) |
| SimMatchTest (old TeleOpLogic) | 3 | pass |
| ParkPlanTest / AutoWrappersTest / AutoAimTest / AutoFlowTest (AUTO) | 18 / 2 / 3 / 4 | pass |
| TourPlanTest (Field Tour) | 21 | pass |
| BlockerSequenceTest (AUTO shooting sequence) | 17 | pass (2 new: noise, cap) |
| LoopCostSimTest (new) | 2 | see section 5 |

Review round 1: the filter for "lock on a coasting feed" is removed. `SimRobot.manualLockRule` now **fails** any
lock on a stack moving >= 45 t/s within 0.15 s of the feed stop, and any feed within 0.12 s of the unlock.

## 3. Robot test checklist

Do all of this with the robot on blocks first, then on the field. Watch the gate and the kicker.

### MANUAL (`LR1 TeleOp MANUAL (backup)`)
1. X (flywheel on). Wait for READY. The **kicker must stay still** and the gate locked (no RB). Watch for 10 s.
2. **Hold RB:** the gate opens at once, then the indexer (0.9) and kicker run, and 4 balls go out. The "Last button"
   line reads "SHOOTING: gate open, feeding".
3. **Release RB mid-volley:** the kicker and indexer stop at once, and the gate locks a moment later (within
   0.15 s). Check that no ball gets pinched.
   - **Open delay (bench):** check the 0.12 s open delay (`ManualFeed.OPEN_DELAY_S`, TODO bench-verify). On a
     slow-motion video of a hold, the gate must be fully out before the indexer and kicker start. Raise it if the
     stack touches the lock.
4. Hold RB, then hold LB: the feed and kicker pause and the gate stays open. Release LB: it goes on. Press B: the
   gate locks and the flywheel turns off.
5. Hold RB with the flywheel off: it only stores (gate locked). A full stack shows "stack packed" with no INDEXER JAM.
6. Sag: a 4-ball volley pauses below 85 % and goes on at 90 %. If that is too slow, decide on `FEED_HOLD_FRACTION`.
7. **Two runs with a Driver Hub STOP in between** (the servo PWM fix): run 1 shoots, then press STOP. In run 2 the
   gate and kicker must answer normally (gate locks and unlocks, kicker spins only while RB is held).

### RED / BLUE (`LR1 TeleOp RED`, `LR1 TeleOp BLUE`)
1. Run `LR1 Roller Calibrate (rollers EMPTY)` first. RED/BLUE need it for STACK EMPTY.
2. X (aim on), then tap RB: SHOOT ALL. After STACK EMPTY, B or aim lost: **the gate locks within about 0.3 s, and
   never later than 1.0 s**. If "GATE FORCED CLOSED (1.0 s cap) while the indexer read X t/s" appears on the "!!"
   line, write down X. It stays until the next opening and is also in the CSV's last column. Shot logs are in `/sdcard/lr1/teleop_*.csv` (gate column).
3. The **kicker stays still while the gate is CLOSED**: aim on, flywheel ready, no RB, for 10 s.
4. RB store into a full stack: "stack packed", no INDEXER JAM, and the stack must not keep pushing on the lock.
5. **Two runs with a STOP in between**, as for MANUAL.

### PARK AUTOs (`LR1 PARK RED / BLUE`, `LR1 LEAVE BALLS + PARK RED / BLUE`)
1. Each one parks as before. They do not shoot, and the gate stays LOCKED all through the AUTO.
2. The AUTO to TeleOp hand-off: the TeleOp INIT shows the carried pose. After PLAY the gate is written to LOCK once.
3. **Two runs with a STOP in between** (AUTO, STOP, AUTO again): the gate holds LOCK in run 2.

### Bench (optional)
- `LR1 Shoot Test (web)` is unchanged and is still the reference. Compare its feel with MANUAL hold-to-shoot.

## 4. Proposal: hold-to-shoot for RED / BLUE (`DriverMapLogic`), for the team to decide

**Today in RED/BLUE:** tap RB for SHOOT ALL, which latches. The sequence is: the gate waits for aim, range, ready
and slow speed; BACK_OFF (40 ticks); OPENING with a 0.71 s dwell; then OPEN with a feed of **0.19**
(`cfg.feedIndexerPower` = `LR1Config.INDEX_LOAD_POWER`, shared with AUTO). The feed pauses in every flywheel dip
until the speed is back, about 1 s per ball: accurate but slow. STACK EMPTY uses verified indexer distance plus
roller-grip windows. CLOSING waits for stillness (now capped at 1 s).

**What hold-to-shoot would take:**
- Skip BACK_OFF and the OPENING dwell (gate open at once while RB is held and every aim gate passes). On release go
  straight to CLOSED (no CLOSING).
- That touches:
  - the back-off reference, "ball at the kicker" and the first-dip retry (rounds 30-38);
  - FEED STUCK;
  - the pause grace;
  - the settle;
  - STACK EMPTY and the roller "gentle pull" windows, which assume a latched volley (rounds 18-31).
- The RB store-while-waiting rule (BB01 F1) also conflicts: today, RB held while the gates wait means store.
- About 40 test classes (about 210 tests: DriverMapLogicTest, ShootAll, Sim and Rounds 2-38) encode the tap-volley
  semantics. Most would need rewriting. **Estimate: 1-2 days with reviews. Too risky before 13 Dec.**

**Feed 0.19 to 0.9 (separately):**
- Option A, smaller, about half a day: keep tap / SHOOT ALL, set `cfg.feedIndexerPower` to 0.9 for TeleOp only (not
  AUTO). Let the feed run non-stop through ball dips above 85 % RPM, as MANUAL does (`volleyFeeding` / `feedLow`).
- Risks:
  - **Aim gates:** a pushed ball may still leave after a gate is lost (the stack moves about 4.7× faster).
  - **STACK EMPTY and FEED STUCK:** the distance, the 5-tick / 1 s window and the 0.4 s first-dip clock were tuned at
    0.19.
  - **Dip counting:** several balls share one dip.
  - **Pack rule while open:** the stack stalls behind the kicker at 0.9.
- Tests needed:
  - sim volleys at 0.9, 1-4 balls, both alliances: all fired, no violations, no false STACK EMPTY;
  - aim lost mid-volley: no shot after the loss;
  - ±20 encoder noise;
  - slow spin-up (round 7);
  - lagged readings (rounds 21 / 33);
  - shoot while sliding.

**Recommendation:** keep RED/BLUE as they are for 13 Dec (accurate). Use MANUAL when fast volleys matter. If the
team wants faster RED/BLUE, do option A on Friday with the sims and test it on the robot on Saturday morning.

## 5. Loop-time findings (task 7)

No robot was available, so the per-loop hub commands were **counted** on the sims (`LoopCostSimTest`). They are
priced at an assumed 2.5 ms per bulk read and per `getCurrent`, with 2 hubs.

| Situation | Current reads per loop | Hub I/O per loop (est.) |
|---|---|---|
| RED, idle (aim off) | turret 0.2 | ~5.5 ms |
| RED, RT intake | roller 1.0 + turret 0.2 | **~13 ms (5 ms of it the roller `freshen`)** |
| RED, SHOOT ALL volley | roller 0.25, indexer 0.55, turret 0.2, shooter 0.2 | ~9.2 ms (1.2 ms freshen) |
| RED volley, currents every 5th loop (proposal) | /5 | ~6.2 ms |
| MANUAL hold-to-shoot | indexer 1.0, shooter 0.2 | ~8 ms |

How each part costs:
- **`rollers.freshen = hw::refresh`:** each roller current read clears **both** hubs' bulk caches, so it costs an
  extra bulk read on the roller hub and one more on the other hub at the next getter. That is about 5 ms per read.
  During RT intake it runs every loop, so it is the biggest single item.
- **Indexer:** reads its current every loop it is commanded.
- **Turret:** every 5th loop, and every loop while powered or in the slow zone.
- **Shooter:** every 5th update, and every update while its guard watches.
- **Not in the sim:** the Pinpoint I2C read (several ms, every loop in RED/BLUE), the AprilTag camera processing,
  telemetry and the CSV log.

The 11 ms to 51 ms jump in the 10 Dec **web** runs is **not explained by hub reads**. ShootRig already reads
currents only every 5th loop. The likely causes (not proven) are:
1. `WebCfg`: ShootRig reads about 15 dashboard config values **every loop**. Each read takes the dashboard's config
   lock, which competes with the browser's web socket while the browser is connected.
2. Dashboard telemetry every 4th loop.
3. A CSV row with about 20 `String.format` calls every loop.

To check: compare the loop time (from the `t` column of `shoottest_*.csv`) with the browser closed and open.

**No change made.** Reading roller currents every 5th loop would cut about 3 ms in a volley and up to about 8 ms
during intake. But the roller readings and their paired fresh speed drive the grip and STACK EMPTY logic (rounds
20-31, dwell credit per reading). Thinning them out is not proven safe, and no test shows it keeps jam and grip
detection. I propose it as a post-event change, with grip-window tests at a 5-loop cadence.

## 6. OpMode list (task 9): KEPT and DISABLED

All hiding is done with `@Disabled` (each line says why). No code was deleted. Unit tests and other classes still
use the BIOBUZZ classes. The other agent's FLOWER-scoop AUTO and "scoop from flowers" OpMode are not affected. When
merging that branch, keep its new OpModes enabled.

**KEPT (visible, 26):**

| OpMode | Why |
|---|---|
| LR1 TeleOp RED / BLUE | competition TeleOp |
| LR1 TeleOp MANUAL (backup) | backup TeleOp (hold-to-shoot) |
| LR1 PARK RED / BLUE, LR1 LEAVE BALLS + PARK RED / BLUE | event AUTOs |
| LR1 AUTO COLLECT FLOWER + PARK RED / BLUE | event AUTO option (auto-scoop); the gate stays LOCKED throughout |
| LR1 Scoop Flower | FLOWER collect TeleOp (auto-scoop); the gate stays LOCKED throughout |
| LR1 Field Tour (every tile) | pose / drive check on the field |
| LR1 Shoot Test (web) | ShootRig, the shooting reference |
| LR1 Shot Table Builder (web) | uses the same ShootRig; the shot table is still being tuned |
| LR1 Kicker Test (only kicker) | current kicker debugging |
| LR1 Turret Swing 90 (slow) | current turret debugging |
| LR1 Scoop Jog, LR1 Blocker Jog (port 5), LR1 Kicker Jog (dead space) | pit adjustments |
| LR1 Roller Calibrate (rollers EMPTY) | required before matches (RED/BLUE STACK EMPTY) |
| LR1 System Check (wiring) | pit wiring check |
| LR1 Component Test, LR1 Auto Check | pit component checks |
| LR1 Localization + AprilTag Test | the TeleOp uses the camera (`LocalizerProvider.USE_CAMERA`) |
| LR1 Pedro Line / Localization / Strafe Test | the PARK AUTOs drive with Pedro |

**DISABLED (hidden, 36: 33 new + 3 that were already hidden):**

| OpMode | Why |
|---|---|
| BioBuzz TeleOp, BioBuzz AUTO RED / BLUE, OLD AUTO RED / BLUE, BioBuzz Arm Setup / Calibration / Field Tour / Pinpoint Setup / Shot Log / System Check / Tune / Vision Test / Wiring Check | old v1 (BIOBUZZ) robot |
| Hello World, Motor Test, TEST Indexer + Flywheel, StarterBot Mecanum Chassis Teleop | old v1 code outside lr1 (groups "Test" / "StarterBot"). I treated them as BIOBUZZ ("old v1 code outside lr1"). |
| Mec BioBuzz StarterBot Teleop | was already hidden |
| LR1 AUTO RED / BLUE (skeleton) | was already hidden (shooting AUTO, 8 Dec) |
| LR1 BL0 Blocker Back-drive Torque, LR1 BL1 Blocker 200 Cycles | old blocker crank benches, done |
| LR1 Blocker v17 Cal | v17 not fitted; re-enable when it is (the README says so) |
| LR1 Servo PWM-off Test (per servo) | done; the PWM fix is global |
| LR1 Wheel Friction, LR1 Wheel Deep, LR1 Wheel Ratio Check, LR1 Straight Line Test | drive diagnosis done |
| LR1 Motor + Drive Test (all motors) | first wiring test done; covered by System Check / Component Test |
| LR1 S-cal Shooter Speed + Scatter, LR1 Flywheel 6000 FULL SPEED | old shooter benches |
| LR1 I6 Indexer Run-in + Speed Step, LR1 S2 Ball Count | old indexer benches, done |
| LR1 Gate Angle Test (web) | LOCK 85 decided, done |
| LR1 Pinpoint Test | superseded by Pedro Localization / Pinpoint tuner and the Field Tour |

## 7. Decided without asking (please check)

1. **The 45 threshold is not applied to the RED/BLUE pack rule while the gate is open** (20 kept there). The sim
   showed that a slow spin-up stalls the volley at 45. With the gate locked (storing), 45 is used, as the plan asks.
2. **Review round 1:** MANUAL no longer locks at once. It waits for a still reading or 0.15 s, as decided.
3. **MANUAL keeps the 85 % / 90 % pause.** The first feed of a hold also waits for "at speed, settled 0.15 s", as
   the old SHOOT ALL did.
4. **MANUAL's old tap-volley features are removed:** STACK EMPTY, the no-dip fallback and the 8 s cap. A held RB
   with an empty robot just keeps the gate open until release.
5. **v17 (flag off) still hooks MANUAL's `volley()`, which now means "RB held".** This was not tested with
   `BLOCKER_V17 = true`. Re-check before the v17 blocker is fitted.
6. **The old v1 OpModes in groups "Test" and "StarterBot" are hidden as BIOBUZZ.**
7. **Kept:** LR1 Auto Check, Shot Table Builder (web) and Localization + AprilTag Test. Remove them later if the
   list is still too long.

## 8. Review round 1 (01:24), fixed in ddfaceb

1. **(GPT HIGH) MANUAL feed onto a still-closing lock.**
   - Fix: the OpMode writes the UNLOCK first; the LOCK is still written last, after the zero feed powers. In
     `ManualFeed` hold mode the indexer and kicker stay 0 for `OPEN_DELAY_S` = 0.12 s after the unlock (TODO
     bench-verify).
   - **Volley time impact:** press to feed goes from 0.02 to 0.14 s. Press to ball 4 at speed goes from about 0.44 to
     0.56 s (sim). That is **+0.12 s once per hold**, not per ball.
2. **(GPT HIGH + Opus) Pinch on exit.** On every exit (release, B, a fault, flywheel off / no shooter) the indexer
   and kicker go to 0 at once.
   - The gate stays open until a **new** indexer sample reads < 45 t/s, or `HOLD_CLOSE_MAX_S` = 0.15 s after the
     real zero write, then locks. It never locks in the release loop itself.
   - Pressing again while it is still closing feeds again at once (the gate never left open).
   - Impact: the lock comes up to 0.15 s later (usually 1-3 loops).
   - The sim filter is removed and the new sim rule asserts both limits. ManualSimTest covers all four exits; new
     ManualFeedTest and ManualLogicTest cases were added.
3. **(GPT MED) The 1 s cap forces a lock on a moving reading.** Kept as decided.
   - RED/BLUE now show **"GATE FORCED CLOSED (1.0 s cap) while the indexer read X t/s"**. It stays on the warning
     line until the gate opens again and is also in the teleop CSV's last column.
   - AUTO (`BlockerSequence.capNote`, the speed from LR1AutoBase / ShootControl) shows the same text on the Blocker
     line and in the auto CSV.
   - Tested in DriverMapLogicTest and BlockerSequenceTest.
4. **(GPT MED) Bench kicker against the locked gate.** `LR1 Kicker Jog` and `LR1 System Check` now run the kicker
   only while the gate is commanded OPEN, and 0.12 s after that (the new `KickerGate`, tested in KickerGateTest).
   - Kicker Jog: Y toggles the gate (an unlock is written before the kicker, a lock after the kicker is 0). The hint
     is "kicker held: open the gate (Y) to run the kicker".
   - System Check: Y already marks a device OK, so **X on the kicker screen** toggles the gate. The hint is "open the
     gate (X on this screen)". With no blocker configured the kicker is refused, because the lock state is unknown.
   - Changing device locks the gate again.
   - Both stay enabled.
   - Not changed: the Kicker Jog D-pad indexer jog can still push the stack into a locked gate, and the kicker in
     `LR1 Kicker Test (only kicker)` / Component Test / Auto Check was not reviewed. Check them before using them with
     balls in the robot.

## 9. Review round 2 (01:36)

1. **(HIGH) Tap, release, re-press inside the 0.12 s fed early.** `ManualFeed` keeps `openT` from the FIRST unlock.
   - A re-press while CLOSING goes to FEED only if `t - openT >= OPEN_DELAY_S`. Otherwise it goes back to OPEN and
     keeps the original `openT`.
   - Tested in ManualFeedTest (`aRePressInsideTheOpenDelayKeepsTheFirstUnlocksTimer`) and ManualSimTest
     (`aTapReleaseRePressInsideTheOpenDelayNeverFeedsEarly`).
2. **(HIGH) A slow loop shortened the open delay.** LR1TeleOpManual now reads a fresh clock right after the unlock
   `setPosition`, and `ManualLogic.unlockWritten` / `ManualFeed.unlockWritten` move `openT` to that real write.
   - Tested in `theOpenDelayCountsFromTheRealUnlockWrite`.
3. **(MED) Kicker coast.** The lock now also waits `KICKER_COAST_S` = 0.10 s (TODO bench-verify) after the kicker's
   last powered write, which `feedWritten` stamps. It is still capped by the 0.15 s maximum.
   - The sim kicker-coast check is back on for MANUAL (`SimRobot.manualKickerCoastS`).
   - Tested in ManualFeedTest and ManualSimTest (`aStillIndexerAtReleaseStillWaitsForTheKickersCoast`, where the
     stack jams while the kicker runs).
   - Mutation check: dropping the coast rule makes the sim test fail.
   - Impact: when the stack is already still at release, the lock now comes about 0.10 s after the kicker's last
     power (was 1-2 loops). With a moving stack it is unchanged (0.15 s at most).
4. **(MED) Timeout closes skipped the warning.** In `DriverMapLogic`, every timeout close now shows "GATE FORCED
   CLOSED": the `closeMaxWaitS` close with no still readings, and the `closeCapS` cap. The text is "... with NO
   indexer speed reading" when the speed is missing. Only a close on proven stillness is a normal close.
   - Tested: missing readings, sustained motion (300 t/s), and the still close (no fault).

## 10. Review round 3 (01:45)

**(GPT MED) The kicker coast counted from the wrong write.** The 0.10 s timer started at the kicker's last powered
write, so a slow release loop gave only about 20 ms of real coast.
- `ManualFeed` now starts it at the FIRST ZERO kicker write after the kicker was powered: the release, B, fault or
  LB-pause loop.
- The time is moved to the real write by `feedWritten`, which the OpMode calls with a fresh clock read right after
  the kicker and indexer writes, as for `unlockWritten`.
- The 0.15 s cap counts from the same real zero write and is unchanged.
- Tests:
  - `aDelayedReleaseWriteStillGivesTheKickerItsFullCoast`: a 160 ms late zero write does not lock before 0.10 s after
    it, and the cap is at 0.15 s after it;
  - `aPauseBeforeTheReleaseStartsTheCoastAtThePause`.
- Impact: with a still stack, the lock now comes 0.10 s after the release loop's zero write (one loop later than in
  round 2).

## 11. FLOWER collect (branch auto-scoop, merged into event-13dec)

**Merge.** `git merge auto-scoop` (HEAD 4a9fcaa) gave merge commit 7a87b21, with **no conflicts**.
- MotorGuard took auto-scoop's version (the overcurrent timer is kept across unread loops, and a zero command resets
  it first), because this branch never changed MotorGuard.
- LR1Config and README_LR1.md merged on their own. LR1Config keeps both the 45 t/s still threshold and the 1 s cap.
  The README has both the OpMode list and the FLOWER section.
- Follow-up after the merge:
  - `FlowerCollect`'s packed-stack rule (the indexer storing into the LOCKED gate) now uses the 45 t/s still
    threshold (`cfg.idxStillTicksPerS`), not 20. A new FlowerCollectTest case shows the rule rests on a -20 / 0 / +20
    encoder.
  - The FLOWER OpModes never open the gate. They write LOCK at PLAY, keep the kicker and flywheel at 0 every loop, and
    shut down with `stopAll` (LOCK), so there is no CLOSING and the 1 s cap does not apply.
  - The 3 new OpModes are enabled and in the KEPT list.

**The OpModes.**
- **LR1 AUTO COLLECT FLOWER + PARK RED / BLUE** (group LR1).
  - The robot starts EMPTY; no balls are placed around it (11 Dec afternoon, coach - see 12c).
  - INIT works as in the PARK AUTOs: A / B picks the slot, D-pad LEFT = CELL WALL / RIGHT = ALLIANCE WALL (it never
    drives until the start is confirmed), D-pad up / down sets the wait, HOLD X 1 s zeros the turret.
  - Route: back 6 in off the start wall (was 24 in, see 12c), Pedro to the deploy station of **our alliance-wall FLOWER**, collect, then
    the PARK AUTO's lane into the slot. The collect starts only if the worst case (12.2 s) plus the park still fits
    by 27 s; otherwise it parks straight away.
  - Model time is about 20-21 s worst case; the full sim parks at about 10 s.
  - **Tell the partner:** we use the alliance-wall FLOWER from about 3 to 13 s, so they should stay off the audience
    half of our wall.
- **LR1 Scoop Flower** (TeleOp).
  - At PLAY the scoop state is UNKNOWN: drive clear, then press **B** to lift.
  - **A** = AUTO COLLECT at the current pose (any stick stops it).
  - **X** = MANUAL COLLECT: scoop down, collector and indexer on, the driver drives. X again stops; X or B once more
    lifts at once.
  - **B** = stop, and lift when clear (B again = lift now). **Y** = clear a JAM.
  - Never shoots.
- **The collect sequence** (`FlowerCollect`, pure Java and unit tested): SETTLE, DEPLOY (scoop down onto its stop),
  IN (collector 0.8 + indexer at the store power 0.4 into the LOCKED gate, creep in until the stop face touches the
  FLOWER), 3 wiggles, DWELL 0.6 s, BACK_OFF, then STOW.
  - No wheel ever goes above 0.25, and none above 0.35 while the scoop is down.
  - A move with no progress for 0.3 s ends, so it never keeps pushing.
  - It never stows AT the FLOWER: the scoop stays limp until the robot is 3 in clear and still.

**Decisions (auto-scoop rounds 1-4, reviewed).**
- Scoop UP at PLAY in the AUTO.
- The contact overreach is 0.5 in.
- A pose loss leaves the scoop limp. In the AUTO, a pose that comes back gives one controlled back-off.
- MotorGuard keeps its overcurrent timer across unread loops.
- One button action per loop in Scoop Flower.
- A pose jump check: 4 in / 20 deg while the collect holds the wheels. A reboot to (0, 0, 0) is a hard fault.
- A recovery may only start if the park still fits by 27 s; otherwise it stays put.

**Round 5 fixes: made AFTER the final review round, NOT reviewed.**
- **No park on an uncertain pose:** any pose that comes back after a dropout of more than 0.1 s during the collect
  leads to the controlled back-off and stow, then the robot **stays put** (phase `NO_PARK`, "!! no park: pose
  uncertain after dropout").
- **No inward stroke on a corrected pose:** a return after a gap of more than 0.1 s during IN / WIGGLE / DWELL ends
  the inward collection at once and goes straight to the controlled back-off.

**Open items (from auto-scoop).**
- There is no proven ball count on LR1: the collect stops on its 6 s cap (AUTO) or on X / 20 s (Teleop).
- The POLLEN size (5 in) is an assumption.
- The DEPLOY / CONTACT distances and the creep gains are design numbers until the robot test.
- The back-off is now 6 in (12c); check the first turn on the robot.
- All `FlowerCollect` tuning constants are TODO (robot tune).
- Robot checklist: README_LR1.md "FLOWER collect", steps 1-8. These cover the scoop on blocks, collecting by hand,
  the A sequence, the limp / stop cases, JAMs, packing on the gate, the full AUTO on all 16 combinations, and the
  partner rehearsal.

## 12. 11 Dec afternoon: prompt strokes (event-13dec, after the robot runs - not reviewed yet)

- **Early deploy: DROPPED** (coach: "not worth 0.6 s"). It was built and reviewed once this afternoon (the scoop down
  during the last approach leg), then removed completely: no EARLY state, no window / hold rules, no sequencer hooks,
  no tests left. The AUTO stops, settles and deploys every time.
- **Prompt strokes** (log `flower_20261211_131435`, WIGGLE_BACK 1.03 s / WIGGLE_IN 0.90 s): the P creep crawled at
  1-3 in/s near the targets, the back stroke waited for a 2.8 deg heading drift to settle, its target was 2 in from
  the planned (not the real) contact, and the contact needed 0.3 s of no progress. Now: >= 0.10 power on the strokes,
  along-error arrival with a 3 deg heading tolerance, 2 in from the real contact, contact confirmed after 0.2 s once
  moving. Sim (50 % drag): back <= 0.6 s, in <= 0.7 s.
- Robot check: one AUTO from each start; the scoop must land clear of the FLOWER; strokes ~0.3-0.6 s each.

### 12b. Collect review round 1 + collector tail (not reviewed yet)

- Contact needs >= 0.3 in of forward travel; a stall > 1.5 in short = failed stroke -> normal back-off (logged).
- Collector tail: collector + indexer keep running through the settle, the lift and 1.5 s after the STOW command
  (into the first PARK leg); off at once on a jam / fault / B / the 28 s cut. Same in Scoop Flower.
- Roller dips 0.4-0.7 in log 131435 = the MotorGuard current taper on the read loops (3.5-4+ A, heavy load, not a
  false trip); 0.17 s at >= 4 A, the guard trips at 0.3 s. Thresholds unchanged; roller amps / speed now logged.

### 12c. Early deploy dropped, review round 2, no balls around the robot (not reviewed yet)

- Early deploy removed (above). Kept: station 3 in back, DRIVE_SPEED 0.8, CREEP_POWER 0.20, DWELL 0.3 s, 1 wiggle,
  the stroke fixes, the false-contact rule, the collector tail, the roller logging.
- Scoop Flower: B after an X stop (CLEAR_WAIT, feed on) stops the collector + indexer on that loop, then the lift.
- In CLEAR_WAIT the feed stops after `FEED_CLEAR_WAIT_MAX_S` 1.5 s whatever the lift does (the 20 s manual cap
  had left the rollers running 60 s).
- Coach: the FLOWER AUTO is not combined with the 4-balls-outside (LEAVE BALLS) setup. The robot starts EMPTY, no
  balls around it; the preload clearance is gone from the plan and the tests; INIT screen says so.
- Back-off 24 -> **6 in** on both starts: 5 in is the smallest whole inch that keeps every leg clear (walls, HIVE,
  FLOWERs, a partner on the other start) and lets the robot turn in place to any heading there; + 1 in margin
  (`theBackOffIsTheSmallestClearOnePlusMargin`). One leg from there straight to the station: the ALLIANCE-wall
  slide and the CELL-wall detour via the old station are no longer needed (the diagonal clears the HIVE from 6 in).
  Model: approach ~0.8 s shorter from the CELL WALL (3.6 -> 2.8 s), ~1.1 s from the ALLIANCE WALL (2.9 -> 1.8 s).

## 13. 11 Dec evening: START with the INTAKE toward the HIVE, turret HOME = FRONT (coach, for 13 Dec)

Commits (branch `event-13dec`): `1998493` generic turret model (centre +- half-range, LOAD range as centre + half,
behaviour unchanged), `4eddc48` HOME = FRONT +-90 and the twisted starts (FLOWER AUTO untouched), `39ebc46` tests,
`e56ffca` TeleOp INIT lines, `ac9ca27` docs, then the front LOAD RANGE commit (coach). Tests: **934 run, 0 failures, 0 errors**
(`.\gradlew.bat -q :TeamCode:testDebugUnitTest assembleDebug`, counted from the XML; `TeamCode-debug.apk` built).

### Turret LOAD RANGE: now around the FRONT (coach confirmed on 11 Dec the front hand-off is tested)

The v13 design allowed the hand-off only at turret 90..270 (BioBuzzBot2 `docs/DESIGN.md`: near turret 0 the kicker
over-squeezed the ball on the last Gecko 32), so the first version of this change kept 90..270 and flagged it (the
RED / BLUE TeleOp could then neither store nor SHOOT ALL). **The hardware has already changed and the coach confirmed
on 11 Dec the front hand-off is tested**: `LR1Config.TURRET_LOAD_CENTER_DEG = 0` (same half-width 90) = -90..+90, the
whole turret range. RB stores on the mark, SHOOT ALL feeds with the turret at ~0; the INIT warning is gone. MANUAL
(no LOAD RANGE gate) and the FLOWER AUTO (stores on the mark) are inside the range now.

### Start poses (decided: same tape marks, turned 180 deg)

The "audience wall" start IS the existing CELL WALL mark (the audience wall in front of our up CELL); the ALLIANCE WALL
mark stays too. REAR bumper on the wall, intake toward the HIVE; tracking centre 7.99 in off the wall (CAD rear
-213.5 mm + 10.5 mm; was 9.86 in with the intake on the wall).

- CELL WALL RED (-12.7, -62.51, +90 deg); INIT text: **"CELL WALL tape mark on the AUDIENCE wall (in front of our up
  CELL): REAR bumper ON the wall, INTAKE toward the HIVE"** (TeleOp RED / BLUE INIT "Start: ...", PARK AUTOs D-pad LEFT).
- ALLIANCE WALL RED (-62.51, 0, 0 deg); INIT text: **"ALLIANCE WALL tape mark on our alliance wall, midway between the
  FLOWER and the LOADING ZONE: REAR bumper ON the wall, INTAKE toward the HIVE"** (PARK AUTOs D-pad RIGHT).
- PARK / LEAVE BALLS: leg 0 = straight FORWARD (CELL WALL 24 in so the rear clears a side preload before the turn -
  12 in hit one in the footprint test; ALLIANCE WALL 24.9 in straight to the lane), then the lane at heading 0 and
  straight BACK into the slot, rear 3 in off the wall. No leg turns > 90 deg (the ALLIANCE start would otherwise need a
  180 next to the partner). The park heading changed too (intake toward the field, no longer toward the wall).
  Checked: swept CAD footprint vs walls / HIVE / FLOWERs, a partner in the other slot (>= 1 in), the preloads, the 28 s
  cut with the 20 s maximum wait.
- FLOWER AUTO: own `FlowerPlan.start / park / startMark / LEAVE_BALLS_SETUP` = exactly the old values; its tests only
  call `FlowerPlan.start / park` instead of `ParkPlan.start / park` (assertions unchanged).
- `LR1 AUTO (skeleton)` is still @Disabled; it just follows `StartPoses`.

### Turret model

Signed degrees, 0 = shooter over the intake = the alignment mark, + = CCW (CHECK); `TURRET_CENTER_DEG` 0 +-
`TURRET_HALF_RANGE_DEG` 90 (the one constant for +-180 later). `toRange` puts any direction in [-180, 180),
`legalTarget` clamps to the nearer limit; slow zones +-65..90, speed-cap ramp from +-45, guard LIMIT past +-95, seek
across 0, `TurretZeroMemory` unchanged (ticks; negative side tested), swing bench -90 / 0 / +90, MANUAL jog -85..+85,
auto-aim / AUTO aim from the new starts = turret ~0 (ALLIANCE WALL ~-19), table distance 45.1 in (the turret axis is
now on the wall side of the tracking centre: was 40.8). Camera fusion: `CameraGeometry` already uses 0 = shooter
forward via cos / sin - no change (tested at the new start).

### Check on the robot

1. Alignment mark: on the mark the shooter must point straight over the intake (X zero there). Turn +30 by D-pad /
   bench: CCW from above = + (else `TURRET_SIGN` and the motor direction).
2. Swing bench "LR1 Turret Swing 90": -90, +90, 0 - the cable must not pull at +-90 (current < 2 A).
3. Start marks: the robot square on each mark, rear bumper touching; compare the pose with a camera fix
   (LR1 Localization + AprilTag Test, CELL straight ahead).
4. PARK and LEAVE BALLS from both marks, both slots, on an empty field; LEAVE BALLS with 4 balls touching the sides.
5. RB store + SHOOT ALL from the start mark with balls (front hand-off, turret ~0).

### Review round 1 (13 Dec change): Opus nothing significant; GPT 2 issues, fixed

1. HIGH - MANUAL told the driver to point the shooter BACK and, with no carried zero, jogged +-120 deg around the
   unknown INIT angle (could cross the rear arc outside the cable-safe range). Now: INIT says "turn it on the FRONT
   mark (shooter over the intake), HOLD X 1 s" and that HOLD X zeroes it (as every other OpMode); with NO zero the
   turret does not jog at all; with a zero only -85..+85.
2. MED - with `TURRET_HALF_RANGE_DEG = 180` a +180 target wrapped to -180 (a -359 deg error). Now positions and aim
   directions are separate: `seekPower` / `Turret.seek` take a POSITION (clamped, never wrapped); aim directions go
   through `TurretMath.legalAim(wanted, current)` (the representation nearest the current angle; the other one only if
   that is the only legal one; else the limit on its own side) in RED / BLUE, AUTO and the shot table bench. Tested at
   +-180: 179 -> 180 and -179 -> -180 hold, an aim across the back picks the legal side.

### Review round 2: Opus nothing significant; GPT 3 issues, fixed

1. HIGH - MANUAL INIT HOLD X re-zeroed wherever the turret was (+80 deg with a trusted carried zero -> the jog could
   pass the real +90). Now a trusted zero re-zeros only within 10 deg of the mark ("turret not on the mark: N deg");
   with no trusted zero X is allowed (the crew aligns it on the mark).
2. MED - MANUAL INIT showed "zero OK" from the memory flag; a bump after AUTO was only found at PLAY. Now every INIT
   loop checks the encoder with PLAY's carry rule (`TurretZeroMemory.wouldCarry`, no side effects) and shows
   "!! Turret zero NOT valid (the turret moved): hold X on the mark".
3. MED - Shot Table Builder (AIM_TURRET): FIRE / RB are blocked (a running volley aborted) when the CELL is out of the
   turret's reach or the aim error is > 2 deg (the TeleOp's AimGate), shown as "!! FIRE / RB BLOCKED: ..." on the
   dashboard. Manual aim (AIM_TURRET false) is never blocked.

### Review round 3: Opus nothing significant; GPT 3 issues, fixed

1. HIGH - a trusted re-zero accepted 9.5 deg off the mark let the +85 deg MANUAL jog reach the real +94.5. Now INIT
   HOLD X NEVER resets a trusted zero: within 10 deg it says "zero already good (N deg) - kept", further off "turret
   not on the mark"; only with no trusted zero does X reset the encoder (the crew aligned it on the mark).
2. MED - Shot Table Builder: the auto-aim FIRE permission now needs a TRUSTED, fault-free turret (`zeroTrusted()` and
   no guard fault - `zeroed()` stayed true after a JUMP).
3. MED - the same aim block now also stops the NO_GATE always-on kicker and the FEED continuous indexer (`ShootRig`).

### Review round 4 (bench only): Opus 1, GPT 1, fixed

1. (Opus) Shot Table Builder: the aim block no longer stops the kicker of a GATED volley it aborts - the window goes to
   STOPPING and keeps its kicker on until the feed is still (as an LB abort; no ball parked on a stopped kicker under
   the closing gate). The block still stops the NO_GATE always-on kicker and prevents an RB hold from starting. A 2 deg
   aim error must last 0.2 s to block, and shooting is allowed again only after 0.2 s aimed (the TeleOp's AimGate hold);
   hard reasons (no solution, untrusted / faulted turret, CELL out of reach) block at once (`AimBlock`).
2. (GPT) The turret seek / drive now runs BEFORE the aim check and the feed write, so its guard validates this loop's
   encoder sample (a JUMP faults the turret and blocks the feed in the same loop).

### Final review (round 5): Opus nothing significant; GPT 1 MED (bench only), fixed AFTER the final review - NOT reviewed

- Shot Table Builder: manual aim left the aim filter "allowed", so switching AIM_TURRET on with a reachable CELL 60 deg
  off allowed firing for 0.2 s (NO_GATE + FEED could feed while the turret slewed). Now the `AimBlock` is reset to
  BLOCKED when auto-aim is switched on or the wanted bearing jumps by more than 2 deg, and an aim error blocks at once;
  the 0.2 s grace applies only to a feed already in progress (`ShootRig.feeding()`: a volley, an RB hold or the
  NO_GATE FEED). Tests: `LR1BenchShotTableWebTest`. 943 tests, 0 failures; assembleDebug OK.