package org.firstinspires.ftc.teamcode.doubleshooter.auto;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;

import com.pedropathing.math.Pose;

import com.pedropathing.paths.Path;

/** Red Right route poses and paths (same values as {@link RedRightAuto}). */
public class RedRightPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);

    private final Pose path1 = poseFactory.of(90.5889, 10.5824, -67);

    private final Pose path1Control1 = poseFactory.of(78.087, 19.9639, 0);

    private final Pose point2 = poseFactory.of(70.7963, 122.2417, 255);

    private final Pose point2Control1 = poseFactory.of(133.4019, 20.0417, 0);

    private final Pose point2Control2 = poseFactory.of(130.0759, 110.5352, 0);

    private final Pose point3 = poseFactory.of(50.962, 131.1991, 107);

    private final Pose point4 = poseFactory.of(41.187, 124.75, 297);

    private final Pose point4Control1 = poseFactory.of(53.1981, 114.7333, 0);

    public Path path1() {

        return Paths.curve(start, path1Control1, path1).linear(start, path1);

    }

    public Path path2() {

        return Paths.curve(path1, point2Control1, point2Control2, point2).linear(path1, point2);

    }

    public Path path3() {

        return Paths.line(point2, point3).linear(point2, point3);

    }

    public Path path4() {

        return Paths.curve(point3, point4Control1, point4).linear(point3, point4);

    }

}