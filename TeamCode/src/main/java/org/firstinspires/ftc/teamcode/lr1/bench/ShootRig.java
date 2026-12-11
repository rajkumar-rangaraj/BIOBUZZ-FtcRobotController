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

    /** every loop to /sdcard/lr1/{name}_*.csv (call before start) */
    void log(String name) {
        log = new CsvLog(name, "t", "state", "message", "targetRpm", "rpm", "atSpeed", "shooterFault", "gateDeg",
                "gateArrived", "idxCmd", "idxOut", "idxVel", "idxJam", "packed", "kicker", "rollersOut", "rollersJam",
                "readOk", "volleys");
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
        } else if (!wantHeld && held) {
            heldVolleys++;
        }
        held = wantHeld;

        // ---- gate position (slew or jump) ----
        gateOpenCmd = window.gateOpen() || held;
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
        double kick = run && (noGate || held || (window.gateOpen() && window.kickerOn())) ?   // 10 Dec: never while LOCKED
                                                              // (it pushed the stack onto the lock); RB / volley only
                cfg.num("KICKER_POWER", LR1Config.KICKER_FEED_POWER) : 0;
        double idx = !run ? 0 : held || window.feeding() ? cfg.num("INDEXER_FEED_POWER", 0.9)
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
            log.row(t, held ? "HELD_OPEN" : window.state(), window.message().replace(',', ';'), rpmTarget, shooter.rpm(), atSpeed ? 1 : 0,
                    shooter.faulted() ? String.valueOf(shooter.faultReason()).replace(',', ';') : "", gateDeg, gateArrived ? 1 : 0, idx,
                    indexer.lastOut(), indexer.vel(), indexer.jammed() ? String.valueOf(indexer.guard.lastReason()).replace(',', ';') : "",
                    packed ? 1 : 0, kick, rollers.lastOut(), rollers.jammed() ? 1 : 0, readOk ? 1 : 0, volleys());
        }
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
        tm.addData("Flywheel", "target %.0f  now %.0f RPM  %.1f A  %s", rpmTarget, shooter.rpm(), shooter.amps(),
                shooter.faulted() ? "FAULT: " + shooter.diagnosis().label : shooter.ready() ? "AT SPEED" : "spinning up");
        tm.addData("Indexer", "%.2f  %s%s", indexer.lastOut(), packed ? "packed on the gate  " : "",
                indexer.jammed() ? "JAM: " + indexer.guard.lastReason() + " (Y / CLEAR)" : "ok");
        tm.addData("Collector", "%.2f  %s", rollers.lastOut(),
                rollers.jammed() ? "JAM: " + rollers.guard.lastReason() + " (Y / CLEAR)" : "ok");
        tm.addData("Kicker", "%.2f   %s", hw.kicker == null ? Double.NaN : hw.kicker.getPower(), lastClear);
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
