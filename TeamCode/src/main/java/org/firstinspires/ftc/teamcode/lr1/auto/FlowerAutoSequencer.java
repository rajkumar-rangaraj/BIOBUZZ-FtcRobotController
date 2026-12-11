package org.firstinspires.ftc.teamcode.lr1.auto;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.lr1.teleop.TeleOpConfig;

import java.util.List;
import java.util.Locale;

/**
 * Step machine of "LR1 COLLECT FLOWER + PARK" (pure Java, unit tested + simulated in FlowerAutoSimTest):
 * APPROACH (a {@link ParkSequencer} in LEAVE BALLS mode: back straight off the start wall at once, wait the INIT wait,
 * then Pedro legs to our FLOWER's deploy station) -> COLLECT ({@link FlowerCollect}, the creep controller drives) ->
 * PARK (a second ParkSequencer: the PARK AUTO's lane into the slot) -> DONE.
 *
 * <p>30 s: the collect starts only if now + its worst case + the park estimate fits {@link FlowerPlan#PARK_BY_S}
 * (else it is skipped: straight to PARK), and its back-off is forced by the deadline that leaves the park estimate.
 * Every ParkSequencer rule stays (6 s leg timeout, 8 in corridor, latched localization loss, the 28 s drive cut =
 * FAULT: stop, never skip ahead). A FAULT while the scoop is down = drive 0, collector + indexer off, scoop UP in
 * place (the mechanisms keep being updated until stowed).
 */
public final class FlowerAutoSequencer {
    /** NO_PARK (review 5): the collect ended after an uncertain pose return - backed off, stowed, stays put */
    public enum Phase { APPROACH, COLLECT, PARK, DONE, NO_PARK, FAULT }

    public static final class Out {
        /** start following this Pedro leg now (null = nothing new) */
        public AutoField.Pose follow;
        /** the OpMode must stop Pedro now (entering COLLECT, a fault, a finished leg) */
        public boolean stopPedro;
        /** Pedro may run (follower.update) this loop */
        public boolean pedroDrives;
        /** COLLECT / stowing after a fault: the wheel powers the OpMode writes (null = 0) */
        public double[] drive;
        public double rollers, indexer;
        public org.firstinspires.ftc.teamcode.lr1.teleop.ScoopControl.Cmd scoop =
                org.firstinspires.ftc.teamcode.lr1.teleop.ScoopControl.Cmd.NONE;
    }

    private final AutoField.Alliance alliance;
    private final AutoField.Slot slot;
    private final ParkSequencer approach;
    private ParkSequencer park;
    private final FlowerCollect collect;
    private final List<AutoField.Pose> parkLegs;
    private final double parkS;
    private Phase phase = Phase.APPROACH;
    private double startT = Double.NaN, lossSince = Double.NaN;
    /** 11 Dec (coach): deploy the scoop during the last approach leg when the window allows (false = always stop) */
    public static boolean EARLY_DEPLOY = true;
    private final AutoField.Pose station;
    private final int approachLegs;
    private AutoField.Pose lastHere;
    private double lastHereT = Double.NaN, earlyAt = Double.NaN;
    private String earlyNote = null;
    /** a pose dropout during COLLECT longer than this = hard fault (shorter: FlowerCollect recovers) */
    public static final double COLLECT_LOSS_S = 2.0;
    private org.firstinspires.ftc.teamcode.lr1.logic.AutoFlow.LocalizationWatch watch =
            new org.firstinspires.ftc.teamcode.lr1.logic.AutoFlow.LocalizationWatch();
    private String localizationLost = null;
    private boolean hadDropout = false;
    private String fault = null, note = "";
    private final Out out = new Out();
    private final FlowerCollect.Inputs cin = new FlowerCollect.Inputs();

    public FlowerAutoSequencer(AutoField.Alliance a, AutoField.Start s, AutoField.Slot slot, double waitS,
                               TeleOpConfig cfg) {
        this.alliance = a;
        this.slot = slot;
        approach = new ParkSequencer(FlowerPlan.approachLegs(a, s), ParkPlan.Mode.LEAVE_BALLS, waitS,
                ParkPlan.start(a, s));
        approachLegs = FlowerPlan.approachLegs(a, s).size();
        station = FlowerPlan.approach(a);
        collect = new FlowerCollect(cfg);
        parkLegs = FlowerPlan.parkLegs(a, slot);
        parkS = FlowerPlan.parkSeconds(a, slot);
    }

    /**
     * @param t            seconds since PLAY
     * @param healthReason null = localization healthy this loop, else why not (ShootInterlock.localizationHealth)
     * @param busy         Pedro is following a path
     * @param here         the robot pose (null = unknown)
     * @param still        the robot is still ({@link FlowerCollect.Motion})
     */
    public Out update(double t, String healthReason, boolean busy, AutoField.Pose here,
                      boolean still, boolean rollerJam, boolean indexerJam, double idxVel) {
        boolean healthyNow = healthReason == null;
        if (!healthyNow) {
            hadDropout = true;
        }
        Out o = out;
        o.follow = null;
        o.stopPedro = false;
        o.drive = null;
        o.scoop = org.firstinspires.ftc.teamcode.lr1.teleop.ScoopControl.Cmd.NONE;
        // review 1: the scoop UP right after PLAY (an earlier STOP mid-collect may have left it down; nothing moves in
        // INIT) and NO drive until the swing time has passed
        if (Double.isNaN(startT)) {
            startT = t;
            o.scoop = org.firstinspires.ftc.teamcode.lr1.teleop.ScoopControl.Cmd.STOW;
        }
        if (t - startT < FlowerCollect.STOW_WAIT_S) {
            o.rollers = 0;
            o.indexer = 0;
            o.pedroDrives = false;
            return o;
        }
        Phase before = phase;
        AutoField.Pose pedroHere = healthyNow ? here : null;
        // speed + speed toward the FLOWER from consecutive healthy poses (the early-deploy window)
        double speed = Double.NaN, vAlong = Double.NaN;
        if (pedroHere != null && lastHere != null && t - lastHereT > 1e-4 && t - lastHereT <= 0.15) {
            double dt = t - lastHereT, hs = Math.toRadians(station.headingDeg);
            speed = pedroHere.distanceTo(lastHere) / dt;
            vAlong = ((pedroHere.x - lastHere.x) * Math.cos(hs) + (pedroHere.y - lastHere.y) * Math.sin(hs)) / dt;
        }
        lastHere = pedroHere;
        lastHereT = t;
        // review 2: Pedro phases latch a 0.1 s loss (as the PARK AUTO); in COLLECT a dropout is FlowerCollect's
        // (drive 0, limp after 0.25 s, the pose back = one controlled back-off), a HARD fault only after COLLECT_LOSS_S
        String latchedFault = phase == Phase.COLLECT ? null : watch.update(t, healthReason);
        if (latchedFault != null && localizationLost == null) {
            localizationLost = latchedFault;
        }
        if (phase == Phase.APPROACH) {
            boolean wasActive = approach.legActive();
            o.follow = approach.update(t, healthyNow, latchedFault, busy, pedroHere);
            o.stopPedro |= wasActive && !approach.legActive() && o.follow == null;   // as LR1ParkAutoBase
            if (approach.step() == ParkSequencer.Step.FAULT) {
                fail(approach.fault(), t);
            } else if (approach.step() == ParkSequencer.Step.DONE && collect.active() && collect.early()) {
                o.stopPedro = true;                          // 11 Dec: the scoop is already down - straight to IN
                collect.arrived(t, pedroHere);
                phase = Phase.COLLECT;
            } else if (approach.step() == ParkSequencer.Step.DONE) {
                o.stopPedro = true;
                double worst = FlowerCollect.maxSeconds();
                if (t + worst + parkS <= FlowerPlan.PARK_BY_S) {
                    collect.startAuto(t);
                    phase = Phase.COLLECT;
                } else {
                    note = String.format(Locale.US, "collect SKIPPED: %.1f s + %.1f + park %.1f > %.0f s", t, worst,
                            parkS, FlowerPlan.PARK_BY_S);
                    startPark(here);
                }
            } else if (collect.state() == FlowerCollect.State.EARLY && pedroHere != null) {
                // review 1: the window is enforced EVERY loop until the arrival - out of it (past the station by more
                // than EARLY_MAX_ALONG_IN now or predicted, off the line, off heading) = Pedro stopped at once, wheels
                // 0, the scoop left DOWN limp (FlowerCollect CLEAR_WAIT via the fault), never stowed there
                String out = FlowerPlan.earlyHoldRefusal(station, pedroHere, vAlong);
                if (out != null) {
                    fail("early deploy aborted: " + out, t);
                }
            } else if (!collect.active()) {
                earlyNote = earlyRefusal(t, healthyNow, latchedFault, pedroHere, speed, vAlong);
                if (earlyNote == null && collect.startEarly(t) == null) {
                    earlyAt = t;
                    note = String.format(Locale.US, "EARLY DEPLOY at %.2f s, %.1f in before the station, %.0f in/s", t,
                            pedroHere.distanceTo(station), speed);
                }
            }
        }
        if (phase == Phase.COLLECT) {
            if (healthyNow) {
                lossSince = Double.NaN;
            } else if (Double.isNaN(lossSince)) {
                lossSince = t;
            }
            if (!Double.isNaN(lossSince) && t - lossSince >= COLLECT_LOSS_S) {
                localizationLost = healthReason;
                fail(String.format(Locale.US, "localization lost %.1f s at the FLOWER: %s", COLLECT_LOSS_S,
                        healthReason), t);
            } else if (ParkSequencer.driveRefusal(t) != null) {
                fail(ParkSequencer.driveRefusal(t), t);
            }
        }
        // 11 Dec coach: after a normal stow the collector + indexer keep running COLLECT_TAIL_S (into the first PARK leg)
        boolean feedTail = (phase == Phase.PARK || phase == Phase.NO_PARK || phase == Phase.DONE) && collect.tailActive(t);
        if (phase == Phase.COLLECT || (phase == Phase.FAULT && collect.active())
                || (phase == Phase.APPROACH && collect.active()) || feedTail) {
            cin.pose = phase != Phase.FAULT && !feedTail && healthyNow ? here : null;
            cin.still = still;
            cin.rollerJam = rollerJam;
            cin.indexerJam = indexerJam;
            cin.idxVel = idxVel;
            cin.balls = -1;                                  // no proven ball count yet: the time cap decides
            // review 3: the stow-settle wait is budgeted too; a recovery (the retried back-off after a pose loss)
            // may only START while the back-off, the settle, the stow and the park still fit by PARK_BY_S - later the
            // scoop stays limp and the robot stays put (the drive cut ends the AUTO there: safe, not parked)
            double tail = FlowerCollect.BACK_OFF_TIMEOUT_S + FlowerCollect.STILL_WAIT_S + FlowerCollect.STOW_WAIT_S;
            cin.deadline = FlowerPlan.PARK_BY_S - parkS - FlowerCollect.BACK_OFF_TIMEOUT_S - tail;
            cin.recoverBy = FlowerPlan.PARK_BY_S - parkS - tail;
            FlowerCollect.Out c = collect.update(t, cin);
            if ((phase == Phase.COLLECT || phase == Phase.APPROACH) && collect.poseFault() != null) {
                localizationLost = collect.poseFault();      // review 3: a jumped pose = hard fault, limp, no drive
                fail(collect.poseFault(), t);
                c.drive = null;
            }
            o.drive = phase == Phase.COLLECT ? c.drive : null;   // FAULT: never drive
            o.rollers = c.rollers;
            o.indexer = c.indexer;
            o.scoop = c.scoop;
            if (phase == Phase.COLLECT && !collect.active() && collect.poseUncertain()) {
                // review 5: a pose that came back after a dropout may be biased by up to 4 in: never park on it
                note = "no park: pose uncertain after dropout (" + collect.endReason() + ")";
                phase = Phase.NO_PARK;
            } else if (phase == Phase.COLLECT && !collect.active()) {
                note = "collect: " + collect.endReason();
                startPark(here);
            }
        } else {
            o.rollers = 0;
            o.indexer = 0;
        }
        if (phase == Phase.PARK) {
            boolean wasActive = park.legActive();
            AutoField.Pose f = park.update(t, healthyNow, latchedFault, busy, pedroHere);
            o.stopPedro |= wasActive && !park.legActive() && f == null;
            if (o.follow == null) {
                o.follow = f;
            }
            if (park.step() == ParkSequencer.Step.FAULT) {
                fail(park.fault(), t);
            } else if (park.step() == ParkSequencer.Step.DONE) {
                phase = Phase.DONE;
                o.stopPedro = true;
            }
        }
        if (phase != before && (phase == Phase.FAULT || phase == Phase.DONE || phase == Phase.NO_PARK)) {
            o.stopPedro = true;
            o.follow = null;
        }
        o.pedroDrives = (phase == Phase.APPROACH || phase == Phase.PARK) && ParkSequencer.driveRefusal(t) == null;
        if (ParkSequencer.driveRefusal(t) != null || phase == Phase.FAULT) {
            collect.stopTail();                              // the 28 s cut / a fault: collector + indexer off at once
            o.rollers = 0;
            o.indexer = 0;
        }
        return o;
    }

    /**
     * 11 Dec: null = the scoop may go DOWN now, during the approach - the LAST leg running, localization healthy, the
     * AUTO budget still fits the whole collect + park, and FlowerPlan.earlyRefusal (within DEPLOY_EARLY_IN, heading,
     * on the station line, slow enough, never past the station by more than EARLY_MAX_ALONG_IN)
     */
    private String earlyRefusal(double t, boolean healthyNow, String latched, AutoField.Pose here, double speed,
                                double vAlong) {
        if (!EARLY_DEPLOY) {
            return "early deploy off";
        }
        if (!healthyNow || latched != null || here == null) {
            return "localization";
        }
        if (approach.step() != ParkSequencer.Step.DRIVE || approach.leg() != approachLegs - 1
                || !approach.legActive()) {
            return "not on the last leg";
        }
        if (t + FlowerCollect.maxSeconds() + parkS > FlowerPlan.PARK_BY_S) {
            return "past the AUTO deadline";
        }
        return FlowerPlan.earlyRefusal(station, here, speed, vAlong);
    }

    /** why the scoop did not go down early on the last leg (null = it did / not there yet) */
    public String earlyNote() {
        return earlyNote;
    }

    /** when the early deploy was commanded (NaN = never) */
    public double earlyAt() {
        return earlyAt;
    }

    private void startPark(AutoField.Pose here) {
        watch = new org.firstinspires.ftc.teamcode.lr1.logic.AutoFlow.LocalizationWatch();   // fresh after COLLECT
        park = new ParkSequencer(parkLegs, ParkPlan.Mode.LEAVE_BALLS, 0, here != null ? here
                : FlowerPlan.approach(alliance));
        phase = Phase.PARK;
    }

    private void fail(String why, double t) {
        if (phase == Phase.FAULT) {
            return;
        }
        fault = why;
        phase = Phase.FAULT;
        collect.cancel(t, "AUTO fault: " + why);
        collect.stopTail();                                  // collector + indexer off at once
    }

    public Phase phase() {
        return phase;
    }

    /** the latched localization loss (null = none) */
    public String localizationLost() {
        return localizationLost;
    }

    /** any unhealthy localization sample since PLAY (the pose is then not published for the TeleOp) */
    public boolean hadDropout() {
        return hadDropout;
    }

    public String fault() {
        return fault;
    }

    /** last phase note (collect end reason / skipped) */
    public String note() {
        return note;
    }

    public FlowerCollect collect() {
        return collect;
    }

    /** the current Pedro step (approach / park) for the screen */
    public String step() {
        if (phase == Phase.APPROACH) {
            return "APPROACH " + approach.step() + " leg " + (approach.leg() + 1);
        }
        if (phase == Phase.PARK && park != null) {
            return "PARK " + park.step() + " leg " + (park.leg() + 1);
        }
        if (phase == Phase.FAULT && collect.active()) {
            return "FAULT - " + collect.status();
        }
        return phase == Phase.COLLECT ? "COLLECT " + collect.status() : phase.toString();
    }

    public AutoField.Slot slot() {
        return slot;
    }
}
