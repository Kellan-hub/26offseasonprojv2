package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

public class
Blue12ClosePath {

    public PathChain Path1;
    public PathChain Path2;
    public PathChain Path3;
    public PathChain Path4;
    public PathChain Path5;
    public PathChain Path6;
    public PathChain Path7;
    public PathChain Path8;
    public PathChain Path9;

    public Blue12ClosePath(Follower follower) {
        Path1 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(18.833, 120.531), new Pose(57.368, 104.596))
                )
                .setConstantHeadingInterpolation(Math.toRadians(-126))
                .build();

        Path2 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(57.368, 104.596),
                                new Pose(58.527, 90.688),
                                new Pose(15.356, 83.445)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(-126), Math.toRadians(180))
                .build();

        Path3 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(15.356, 83.445),
                                new Pose(31.581, 75.911),
                                new Pose(16.225, 71.276)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(-90))
                .build();

        Path4 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(16.225, 71.276),
                                new Pose(63.163, 66.350),
                                new Pose(57.368, 104.596)
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(-90))
                .build();

        Path5 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(57.368, 104.596),
                                new Pose(60.555, 54.181),
                                new Pose(15.646, 59.686)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(-90), Math.toRadians(-180))
                .build();

        Path6 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(15.646, 59.686),
                                new Pose(24.918, 68.378),
                                new Pose(16.225, 70.986)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(-180), Math.toRadians(-90))
                .build();

        Path7 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(16.225, 70.986),
                                new Pose(63.163, 66.060),
                                new Pose(57.368, 104.306)
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(-90))
                .build();

        Path8 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(57.368, 104.306),
                                new Pose(61.425, 31.292),
                                new Pose(15.936, 34.769)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(-90), Math.toRadians(-180))
                .build();

        Path9 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(15.936, 34.769),
                                new Pose(60.266, 29.553),
                                new Pose(57.658, 104.306)
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(-180))
                .build();
    }
}
