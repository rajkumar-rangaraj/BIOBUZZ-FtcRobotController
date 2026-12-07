package org.firstinspires.ftc.teamcode.lr1.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;

import java.util.Map;
import java.util.function.BooleanSupplier;

/**
 * A Pedro drivetrain that writes power only while {@code allowed} says so. Follower.update() reads the localizer and
 * then calls drive() in the same call, so a gate that looks at that localizer judges the very sample Pedro is about to
 * drive on: a bad read zeroes the motors instead of driving once. stop() always goes through.
 */
public final class GatedDrivetrain implements Drivetrain {
    private final Drivetrain inner;
    private final BooleanSupplier allowed;
    private boolean blocked;

    public GatedDrivetrain(Drivetrain inner, BooleanSupplier allowed) {
        this.inner = inner;
        this.allowed = allowed;
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        blocked = !allowed.getAsBoolean();
        if (blocked) {
            inner.stop();
        } else {
            inner.drive(powers, manual);
        }
    }

    /** true = the last drive() was refused (motors zeroed) */
    public boolean blocked() {
        return blocked;
    }

    @Override
    public double maxScaling(DrivePowers current, DrivePowers delta) {
        return inner.maxScaling(current, delta);
    }

    @Override
    public void stop() {
        inner.stop();
    }

    @Override
    public void stop(boolean brake) {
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
