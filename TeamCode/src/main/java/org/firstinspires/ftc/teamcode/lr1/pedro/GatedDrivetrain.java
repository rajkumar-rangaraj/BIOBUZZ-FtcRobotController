package org.firstinspires.ftc.teamcode.lr1.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;

import java.util.Map;
import java.util.function.Supplier;

/**
 * A Pedro drivetrain that writes power only while {@code refusal} returns null (non-null = why not: zero instead). Follower.update() reads the localizer and
 * then calls drive() in the same call, so a gate that looks at that localizer judges the very sample Pedro is about to
 * drive on: a bad read zeroes the motors instead of driving once. stop() always goes through.
 */
public final class GatedDrivetrain implements Drivetrain {
    private final Drivetrain inner;
    private final Supplier<String> refusal;
    private String refused;

    public GatedDrivetrain(Drivetrain inner, Supplier<String> refusal) {
        this.inner = inner;
        this.refusal = refusal;
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        refused = refusal.get();
        if (refused != null) {
            inner.stop();
        } else {
            inner.drive(powers, manual);
        }
    }

    /** why the last drive() was refused (motors zeroed), null = it drove */
    public String refused() {
        return refused;
    }

    @Override
    public double maxScaling(DrivePowers current, DrivePowers delta) {
        return inner.maxScaling(current, delta);
    }

    @Override
    public void stop() {
        refused = null;                                 // stopped on purpose, not refused
        inner.stop();
    }

    @Override
    public void stop(boolean brake) {
        refused = null;
        inner.stop(brake);
    }

    @Override
    public Map<String, Object> debug() {
        return inner.debug();
    }

    @Override
    public double interpolateAcceleration(double xRadius, double yRadius, double theta) {
        return inner.interpolateAcceleration(xRadius, yRadius, theta);
    }

    @Override
    public double interpolateVelocity(double xRadius, double yRadius, double theta) {
        return inner.interpolateVelocity(xRadius, yRadius, theta);
    }
}
