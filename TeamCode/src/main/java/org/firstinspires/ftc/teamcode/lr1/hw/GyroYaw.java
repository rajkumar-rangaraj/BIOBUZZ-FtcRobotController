package org.firstinspires.ftc.teamcode.lr1.hw;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;

/**
 * 5 Dec: robot heading from the Control Hub gyro ("imu"). The hub is mounted on its SIDE, so the SDK yaw is wrong;
 * the drivediag logs (16:05-16:17, turning on the spot) show robot rotation on the IMU's Y rate with the default
 * LOGO UP / USB FORWARD parameters: + = counter-clockwise. This integrates that rate. Relative only (since INIT), for
 * the heading hold.
 */
public class GyroYaw {
    private final IMU imu;
    private double headingRad = 0;
    private long lastNs = 0;
    private double lastRateDegS = 0;

    private GyroYaw(IMU imu) {
        this.imu = imu;
    }

    /** null when there is no "imu" in the configuration or it fails to start */
    public static GyroYaw create(HardwareMap hw) {
        try {
            IMU imu = hw.tryGet(IMU.class, "imu");
            if (imu == null) {
                return null;
            }
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP, RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
            return new GyroYaw(imu);
        } catch (Exception e) {
            return null;
        }
    }

    /** Call once per loop. Robot heading since INIT, CCW +, rad. */
    public double update() {
        long now = System.nanoTime();
        AngularVelocity av = imu.getRobotAngularVelocity(AngleUnit.DEGREES);
        lastRateDegS = av.yRotationRate;
        if (lastNs != 0) {
            double dt = Math.min(0.1, (now - lastNs) * 1e-9);   // a stalled loop must not add a huge step
            headingRad += Math.toRadians(lastRateDegS) * dt;
        }
        lastNs = now;
        return headingRad;
    }

    public double headingRad() {
        return headingRad;
    }

    public double rateDegS() {
        return lastRateDegS;
    }

    public IMU imu() {
        return imu;
    }
}
