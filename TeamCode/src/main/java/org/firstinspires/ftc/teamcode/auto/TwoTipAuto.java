package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

@Autonomous(name = "Two Tip Master Piece", group = "BioBuzz")
public class TwoTipAuto extends OpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 270);
    private final Pose shootToGardenPath1 = poseFactory.of(9.4709, 7.6507, 270);
    private final Pose shootToGardenPath1Control1 = poseFactory.of(11.0858, 41.8848, 0);
    private final Pose gardemToShootPath2Start = poseFactory.of(9.4709, 7.6507, 270);
    private final Pose gardemToShootPath2 = poseFactory.of(59.603, 131.7557, 90);
    private final Pose gardemToShootPath2Control1 = poseFactory.of(27.9307, 127.7304, 0);
    private final Pose gardemToShootPath2Control2 = poseFactory.of(57.973, 97.2922, 0);
    private final Pose shootToFlowerPath3Start = poseFactory.of(59.603, 131.7557, 90);
    private final Pose shootToFlowerPath3 = poseFactory.of(46.3911, 136.5297, 90);
    private final Pose shootToFlowerPath3Control1 = poseFactory.of(48.8323, 117.7928, 0);
    private final Pose flowerToShootPath4Start = poseFactory.of(46.3911, 136.5297, 90);
    private final Pose flowerToShootPath4 = poseFactory.of(58.0538, 113.821, 90);
    private final Pose shootToParkPath5Start = poseFactory.of(58.0538, 113.821, 90);
    private final Pose shootToParkPath5 = poseFactory.of(10.0818, 119.0257, 90);

    public void init() {
        shootToGardenPath1();
        gardenToShootPath2();
        shootToFlowerPath3();
        flowerToShootPath4();
        shootToParkPath5();
    }

    public void loop() {

    }
    public Path shootToGardenPath1() {
        return Paths.curve(start, shootToGardenPath1Control1, shootToGardenPath1).linear(start, shootToGardenPath1);
    }

    public Path gardenToShootPath2() {
        return Paths.curve(gardemToShootPath2Start, gardemToShootPath2Control1, gardemToShootPath2Control2, gardemToShootPath2).linear(gardemToShootPath2Start, gardemToShootPath2);
    }

    public Path shootToFlowerPath3() {
        return Paths.curve(shootToFlowerPath3Start, shootToFlowerPath3Control1, shootToFlowerPath3).linear(shootToFlowerPath3Start, shootToFlowerPath3);
    }

    public Path flowerToShootPath4() {
        return Paths.line(flowerToShootPath4Start, flowerToShootPath4).linear(flowerToShootPath4Start, flowerToShootPath4);
    }

    public Path shootToParkPath5() {
        return Paths.line(shootToParkPath5Start, shootToParkPath5).linear(shootToParkPath5Start, shootToParkPath5);
    }
}
