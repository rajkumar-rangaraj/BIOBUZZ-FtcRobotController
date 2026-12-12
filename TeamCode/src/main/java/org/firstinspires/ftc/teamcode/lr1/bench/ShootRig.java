package org.firstinspires.ftc.teamcode.lr1.bench;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotWindow;
import org.firstinspires.ftc.teamcode.lr1.subsystems.ProtectedMotor;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Shooter;

/**
 * The shooting hardware for the two web tests (LR1 Shoot Test (web), LR1 Shot Table Builder (web)): flywheel at a
 * set RPM, collector on (kicker only while RB / a volley), indexer at a low HOLD power into the LOCKED gate until the stack is packed (still for
 * {@link #PACKED_S}: then off, a new try every {@link #REPACK_S}); FIRE = one volley through {@link ShotWindow}. The
 * settings are read each loop from the OpMode's own dashboard group (same field names in both). Write order as MANUAL:
 * feed first, blocker last. Not an OpMode.
 */
final class ShootRig {
    /** still = |indexer vel| < this. 10 Dec log: a parked indexer reads -20 / 0 / +20 (one encoder count), so 20 never
     *  read still and the gate stayed open 7 s after a 2 s feed */
    static final double STILL_TPS = 45;
    /** gate jump (GATE_SPEED_DEG_S 0): assume it arrived after this (s; no feedback) */
    static final double GATE_JUMP_S = 0.25;
    /** HOLD: still this long = packed against the gate, indexer off (below the guard's 0.3 s stall time) */
    static final double PACKED_S = 0.15;
    /** packed: push again after this (a new ball from the collector) */
    static final double REPACK_S = 1.5;
    /** RB: the kicker spins up this long (s) with the gate still LOCKED and the indexer off, so it is at full speed
     *  when the gate drops (11 Dec: same-RPM shots went in / high / low; the ball may creep out while the gate is
     *  still moving). Dashboard KICKER_LEAD_S, 0 = old behaviour (gate, kicker and indexer all at once) */
    static final double KICKER_LEAD_S = 0.15;

    final LR1Hardware hw;
    final Shooter shooter;
    final ProtectedMotor indexer, rollers;
    final ShotWindow window = new ShotWindow();
    private final WebCfg cfg;
    private final WebCfg.Counter fire, abort, clear;
    private final double lockDeg = LR1Config.BLOCKER_BLOCK_POS * LR1Config.SERVO_RANGE_DEG;
    private final double unlockDeg = LR1Config.BLOCKER_RETRACT_POS * LR1Config.SERVO_RANGE_DEG;
    private double gateDeg = lockDeg, gateTargetDeg = lockDeg, gateReachedAt = Double.NaN, lastT = Double.NaN;
    private double holdStillSince = Double.NaN, packedUntil = Double.NaN;
    private boolean gateOpenCmd = true, lastRb = false, lastLb = false, lastY = false, packed = false;
    private int loop = 0;
    private CsvLog log;
    double rpmTarget = 0;
    String lastFireSource = "-", lastClear = "-";
    /** NO_GATE (10 Dec: the gate's LR83 broke): no blocker - servo off, kicker always on, indexer still until FIRE */
    boolean noGate = false;
    /** RB held (or dashboard UNLOCK true): gate unlocked + indexer feeding, locks again on release */
    boolean held = false;
    private int heldVolleys = 0;
    private double heldSince = Double.NaN;
    /** EACH_BALL (11 Dec, 4 from one spot): RB held = the balls go one at a time, each like a single RB tap (which put
     *  4 of 4 in): LEAD kicker spins up, gate LOCKED -> OPEN gate open + indexer feeds -> the flywheel dips (the ball
     *  left) -> SHOT gate LOCKS at once, indexer off, kicker turns KICK_TAIL_S more -> WAIT indexer packs the stack
     *  on the locked gate, until the flywheel is AT SPEED and MIN_GAP_S has passed -> next LEAD. 1st try (gate open
     *  the whole hold) sent balls 1 + 2 together and the next ball hung on the gate axle. */
    enum Ball { LEAD, OPEN, SHOT, WAIT, DONE }
    Ball ball = Ball.LEAD;
    int holdShots = 0;
    private double ballSince = Double.NaN, shotAt = Double.NaN, shotMin = Double.NaN;
    String lastVolley = "-";
    /** shot results marked from the gamepad (IN / HIGH / LOW / SIDE), logged once in the "mark" column */
    private String pendingMark = "";
    final java.util.Map<String, Integer> marks = new java.util.LinkedHashMap<>();
    String lastMark = "-";

    /** every loop to /sdcard/lr1/{name}_*.csv (call before start) */
    void log(String name) {
        log = new CsvLog(name, "t", "state", "message", "targetRpm", "rpm", "atSpeed", "shooterFault", "gateDeg",
                "gateArrived", "idxCmd", "idxOut", "idxVel", "idxJam", "packed", "kicker", "rollersOut", "rollersJam",
                "readOk", "volleys", "mark");
    }

    ShootRig(LR1Hardware hw, WebCfg cfg) {
        this.hw = hw;
        this.cfg = cfg;
        shooter = new Shooter(hw.shooter);
        indexer = new ProtectedMotor(LR1Config.INDEXER, hw.indexer);
        indexer.guard.stallPower = LR1Config.INDEXER_STALL_POWER;
        rollers = new ProtectedMotor(LR1Config.ROLLERS, hw.rollers);
        fire = new WebCfg.Counter(cfg, "FIRE", 0);
        abort = new WebCfg.Counter(cfg, "ABORT", 0);
        clear = new WebCfg.Counter(cfg, "CLEAR", 0);
    }

    /**
     * at START: the gate LOCKED (position first, then PWM - b339031). It may have been left open, so nothing pushes
     * until the lock has settled (as MANUAL's blockerClosedAt).
     */
    void start(double t) {
        if (hw.kicker != null) {                             // kicker PWM on (power first, then PWM - b339031)
            hw.kicker.setPower(0);
            LR1Hardware.pwm(hw.kicker, true);
        }
        noGate = cfg.bool("NO_GATE", false);
        if (noGate) {
            hw.servoOff(hw.blocker);                         // the broken gate: never driven
        } else if (hw.blocker != null) {
            hw.servoTo(hw.blocker, lockDeg / LR1Config.SERVO_RANGE_DEG);
        }
        gateOpenCmd = false;
        gateReachedAt = t + GATE_JUMP_S;
        lastT = t;
        window.startClosed(t);
    }

    /** the gate was commanded open last (shutdown: close only once the feed is still) */
    boolean gateOpen() {
        return gateOpenCmd;
    }

    /**
     * one loop (after hw.refreshBulk)
     *
     * @param rpm       flywheel target (0 = off)
     * @param readOk    the bulk read of this loop worked (a failed read is never "still")
     * @param fireBtn   gamepad FIRE button (one volley per press)
     * @param stopBtn   gamepad ABORT button
     * @param clearBtn  gamepad CLEAR (indexer / collector JAM) button
     */
    void update(double t, double volts, double rpm, boolean readOk, boolean fireBtn, boolean stopBtn,
                boolean clearBtn) {
        double dt = Double.isNaN(lastT) ? 0 : Math.max(0, Math.min(0.1, t - lastT));
        lastT = t;
        boolean run = cfg.bool("RUN", true);
        window.openS = Math.max(0.2, cfg.num("OPEN_S", 2.0));

        // ---- requests ----
        boolean fireReq = fire.changed();
        if (fireReq) {
            lastFireSource = "dashboard FIRE";
        }
        boolean abortReq = abort.changed() | (stopBtn && !lastLb);
        if (clear.changed() | (clearBtn && !lastY)) {
            indexer.guard.clearJam();
            rollers.guard.clearJam();
            boolean rearmed = shooter.faulted() && shooter.resetFault(t);   // a latched flywheel fault (as MANUAL's Y)
            lastClear = String.format(java.util.Locale.US, "JAMs cleared at %.1f s%s", t,
                    rearmed ? ", flywheel re-armed" : shooter.faulted() ? ", flywheel: " + shooter.rearmRefusal(t) : "");
        }
        lastRb = fireBtn;
        lastLb = stopBtn;
        lastY = clearBtn;

        // ---- flywheel ----
        rpmTarget = run ? Math.max(0, Math.min(LR1Config.SHOOTER_MAX_RPM, rpm)) : 0;
        shooter.setTargetRpm(rpmTarget);
        shooter.update(t, volts);
        boolean atSpeed = rpmTarget > 0 && shooter.ready() && !shooter.faulted();

        if (!run) {
            window.abort(t, "RUN off");
        } else if (shooter.faulted()) {
            window.abort(t, "flywheel FAULT");
        } else if (rpmTarget <= 0) {
            window.abort(t, "flywheel target 0");
        } else if (abortReq) {
            window.abort(t, "ABORT");
        } else if (fireReq) {
            window.fire(t);
        }

        // ---- HOLD-TO-SHOOT: RB held (or UNLOCK true) = gate unlocked + indexer feeding, no back-off, no wait;
        //      released = gate locks at once (10 Dec, team's choice) ----
        boolean wantHeld = run && !shooter.faulted() && rpmTarget > 0 && !window.busy()
                && (fireBtn || cfg.bool("UNLOCK", false));
        if (wantHeld && !held) {
            lastFireSource = fireBtn ? "gamepad RB (held)" : "dashboard UNLOCK";
            heldSince = t;
            ball = Ball.LEAD;
            ballSince = t;
            holdShots = 0;
        } else if (!wantHeld && held) {
            heldVolleys++;
            if (holdShots > 0) {
                lastVolley = "last hold: " + holdShots + " balls";
            }
        }
        held = wantHeld;
        double lead = Math.max(0, Math.min(0.5, cfg.num("KICKER_LEAD_S", KICKER_LEAD_S)));
        // KICK_DELAY_S > 0 (11 Dec, Shot Table): RB = gate unlocks AT ONCE, kicker and indexer wait this long, then
        // both start (no kicker lead)
        double kickDelay = Math.max(0, Math.min(5, cfg.num("KICK_DELAY_S", 0)));
        boolean gateFirst = held && !noGate && kickDelay > 0 && !cfg.bool("EACH_BALL", false);
        boolean waitingKick = gateFirst && t - heldSince < kickDelay;
        boolean leading = held && !noGate && !gateFirst && t - heldSince < lead;   // kicker spinning up, gate locked
        boolean heldOpen = held && !leading;

        // ---- EACH_BALL: one ball per gate opening, while RB is held ----
        boolean eachBall = held && !noGate && cfg.bool("EACH_BALL", false);
        if (eachBall) {
            int balls = cfg.integer("BALLS", 4);
            double now = shooter.rpm();
            switch (ball) {
                case LEAD:
                    if (t - ballSince >= lead) {
                        ball = Ball.OPEN;
                        ballSince = t;
                    }
                    break;
                case OPEN:
                    if (now < rpmTarget - cfg.num("SHOT_DROP_RPM", 150)) {
                        holdShots++;
                        ball = Ball.SHOT;
                        shotAt = t;
                        shotMin = now;
                    }
                    break;
                case SHOT:
                    shotMin = Math.min(shotMin, now);
                    if (t - shotAt >= cfg.num("KICK_TAIL_S", 0.15)) {
                        ball = Ball.WAIT;
                    }
                    break;
                case WAIT:
                    shotMin = Math.min(shotMin, now);
                    // next ball when the flywheel is AT SPEED, or (NEXT_BELOW_RPM > 0) once it is back within that much
                    // of the target: faster volley, later balls a little slower (aim ball 1 at the top of the hive)
                    double band = cfg.num("NEXT_BELOW_RPM", 0);
                    if (t - shotAt >= cfg.num("MIN_GAP_S", 0.5) && (atSpeed || band > 0 && now >= rpmTarget - band)) {
                        if (balls > 0 && holdShots >= balls) {
                            ball = Ball.DONE;
                        } else {
                            ball = Ball.LEAD;
                            ballSince = t;
                        }
                    }
                    break;
                default:
                    break;
            }
            double feedS = ball == Ball.OPEN ? t - ballSince : 0;
            lastVolley = String.format(java.util.Locale.US, "ball %d%s  %s", holdShots + (ball == Ball.LEAD || ball == Ball.OPEN ? 1 : 0),
                    balls > 0 ? "/" + balls : "", ball == Ball.LEAD ? "kicker spinning up"
                            : ball == Ball.OPEN ? (feedS > 1.5 ? String.format(java.util.Locale.US,
                                    "gate open %.1f s, NO BALL reached the flywheel (stuck on the gate? empty?)", feedS) : "gate open, feeding")
                            : ball == Ball.DONE ? "DONE - release RB"
                            : String.format(java.util.Locale.US, "gate locked, flywheel recovering (dipped to %.0f)", shotMin));
        }
        gateOpenCmd = window.gateOpen() || (eachBall ? ball == Ball.OPEN : heldOpen);
        double want = gateOpenCmd ? unlockDeg : lockDeg;
        if (want != gateTargetDeg) {
            gateTargetDeg = want;
            gateReachedAt = Double.NaN;
        }
        double speed = cfg.num("GATE_SPEED_DEG_S", 0);
        if (speed <= 0) {
            gateDeg = gateTargetDeg;
        } else {
            double step = speed * dt;
            gateDeg += Math.max(-step, Math.min(step, gateTargetDeg - gateDeg));
        }
        if (Double.isNaN(gateReachedAt) && Math.abs(gateDeg - gateTargetDeg) < 0.05) {
            gateReachedAt = t + (speed <= 0 ? GATE_JUMP_S : 0.05);
        }
        boolean gateArrived = noGate || (!Double.isNaN(gateReachedAt) && t >= gateReachedAt);
        boolean still = !indexer.present() || (readOk && Math.abs(indexer.vel()) < STILL_TPS);
        window.update(t, atSpeed, gateArrived, still);

        // ---- HOLD: push the stack onto the locked gate, stop once packed (never a stall trip) ----
        boolean holding = run && window.holding() && !held;
        double holdPower = cfg.num("INDEXER_HOLD_POWER", 0.4);
        if (!holding || holdPower <= 0) {
            holdStillSince = Double.NaN;
            packed = false;
        } else if (packed) {
            if (t >= packedUntil) {
                packed = false;                              // push again: a new ball may have come in
                holdStillSince = Double.NaN;
            }
        } else if (still && indexer.lastOut() > 0) {
            if (Double.isNaN(holdStillSince)) {
                holdStillSince = t;
            } else if (t - holdStillSince >= PACKED_S) {
                packed = true;
                packedUntil = t + REPACK_S;
            }
        } else {
            holdStillSince = Double.NaN;
        }

        // ---- feed FIRST, then the rollers, the blocker LAST ----
        boolean ballKick = waitingKick ? false : !eachBall || ball == Ball.LEAD || ball == Ball.OPEN || ball == Ball.SHOT && t - shotAt < cfg.num("KICK_TAIL_S", 0.15);
        double kick = run && ballKick && (noGate || held || (window.gateOpen() && window.kickerOn())) ?   // 10 Dec: never while LOCKED
                                                              // (it pushed the stack onto the lock); RB / volley only
                cfg.num("KICKER_POWER", LR1Config.KICKER_FEED_POWER) : 0;
        if (run && kick == 0 && !noGate && !gateOpenCmd) {
            kick = -Math.abs(cfg.num("KICKER_IDLE_POWER", 0));   // 11 Dec idea: kicker slowly BACKWARDS while it is
                                                              // not feeding (gate locked), so a ball cannot creep in
        }
        double idx = !run ? 0 : eachBall ? (ball == Ball.OPEN ? cfg.num("INDEXER_FEED_POWER", 0.9)
                        : ball == Ball.WAIT && t - shotAt < cfg.num("KICK_TAIL_S", 0.15) + 0.2 ? holdPower : 0)
                : leading || waitingKick ? 0 : held || window.feeding() ? cfg.num("INDEXER_FEED_POWER", 0.9)
                : noGate ? (cfg.bool("FEED", false) && atSpeed ? cfg.num("INDEXER_FEED_POWER", 0.9) : 0)   // no gate:
                                                              // FEED true = feed non-stop at speed, else wait for FIRE
                : window.backingOff() ? -LR1Config.INDEXER_BACKOFF_POWER
                : holding && !packed ? holdPower : 0;
        boolean readAmps = loop++ % 5 == 0;
        if (hw.kicker != null) {
            hw.kicker.setPower(clamp(kick));
        }
        indexer.set(t, clamp(idx), readAmps);
        rollers.set(t, run ? clamp(cfg.num("COLLECTOR_POWER", 0.8)) : 0, readAmps);
        if (hw.blocker != null && !noGate) {
            hw.blocker.setPosition(gateDeg / LR1Config.SERVO_RANGE_DEG);   // PWM was enabled once in start()
        }
        if (log != null) {
            log.row(t, eachBall ? "BALL" + holdShots + "_" + ball : leading ? "HELD_LEAD" : waitingKick ? "HELD_GATE_WAIT" : held ? "HELD_OPEN" : window.state(), window.message().replace(',', ';'), rpmTarget, shooter.rpm(), atSpeed ? 1 : 0,
                    shooter.faulted() ? String.valueOf(shooter.faultReason()).replace(',', ';') : "", gateDeg, gateArrived ? 1 : 0, idx,
                    indexer.lastOut(), indexer.vel(), indexer.jammed() ? String.valueOf(indexer.guard.lastReason()).replace(',', ';') : "",
                    packed ? 1 : 0, kick, rollers.lastOut(), rollers.jammed() ? 1 : 0, readOk ? 1 : 0, volleys(), pendingMark);
            pendingMark = "";
        }
    }

    /** a shot result from the gamepad: logged on the next row, counted for the telemetry */
    void mark(String result) {
        pendingMark = result;
        marks.merge(result, 1, Integer::sum);
        lastMark = result + " (after volley " + volleys() + ")";
    }

    /** timed volleys (FIRE) + RB holds */
    int volleys() {
        return window.volleys() + heldVolleys;
    }

    private static double clamp(double p) {
        return Double.isFinite(p) ? Math.max(-1, Math.min(1, p)) : 0;
    }

    void telemetry(Telemetry tm) {
        if (noGate) {
            tm.addLine("NO_GATE: gate servo OFF, kicker always on. Indexer: FEED true = non-stop at speed, or FIRE / RB = OPEN_S");
            tm.addData("FEED", cfg.bool("FEED", false) ? "ON (indexer feeds whenever the flywheel is at speed)" : "off");
        }
        tm.addData("Gate", "%s  %.0f deg (lock %.0f / unlock %.0f)  %s", held ? "HELD OPEN (RB)" : window.state(), gateDeg,
                lockDeg, unlockDeg, held ? "feeding until RB is released" : window.message());
        tm.addData("Volleys", "%d  (last from %s)", volleys(), lastFireSource);
        if (cfg.bool("EACH_BALL", false)) {
            tm.addData("Balls", "%s", lastVolley);
        }
        tm.addData("Flywheel", "target %.0f  now %.0f RPM  %.1f A  %s", rpmTarget, shooter.rpm(), shooter.amps(),
                shooter.faulted() ? "FAULT: " + shooter.diagnosis().label : shooter.ready() ? "AT SPEED" : "spinning up");
        tm.addData("Indexer", "%.2f  %s%s", indexer.lastOut(), packed ? "packed on the gate  " : "",
                indexer.jammed() ? "JAM: " + indexer.guard.lastReason() + " (Y / CLEAR)" : "ok");
        tm.addData("Collector", "%.2f  %s", rollers.lastOut(),
                rollers.jammed() ? "JAM: " + rollers.guard.lastReason() + " (Y / CLEAR)" : "ok");
        double kd = cfg.num("KICK_DELAY_S", 0);
        tm.addData("Kicker", "%.2f  %s   %s", hw.kicker == null ? Double.NaN : hw.kicker.getPower(), kd > 0
                ? String.format(java.util.Locale.US, "RB: gate opens, kicker + indexer after %.1f s", kd)
                : String.format(java.util.Locale.US, "lead %.2f s", cfg.num("KICKER_LEAD_S", KICKER_LEAD_S)), lastClear);
        tm.addData("Marked", "%s   last %s", marks.isEmpty() ? "none" : marks.toString(), lastMark);
    }

    /** shutdown as MANUAL: everything off; an OPEN gate locks only once the feed is seen still */
    void shutdown() {
        if (log != null) {
            log.close();
        }
        boolean interrupted = Thread.interrupted();
        boolean canCommand = !LR1Hardware.dangerousWritesBlocked();
        hw.stopAll(!gateOpenCmd && !noGate);
        if (gateOpenCmd && !noGate && canCommand) {
            interrupted |= hw.blockWhenFeedStill(0.30, 0.35);
        }
        if (interrupted) {
            Thread.currentThread().interrupt();
        }
    }
}
