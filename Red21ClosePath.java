package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

public class Red21ClosePath {

    public PathChain Path1;
    public PathChain Path2;
    public PathChain Path3;
    public PathChain Path4;
    public PathChain Path5;
    public PathChain Path6;
    public PathChain Path7;
    public PathChain Path8;
    public PathChain Path9;
    public PathChain Path10;
    public PathChain Path11;
    public PathChain Path12;
    public PathChain Path13;

    public Red21ClosePath(Follower follower) {
        Path1 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(110.519, 135.613),
                                new Pose(67.840, 54.318),
                                new Pose(120.211, 59.788)
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .build();

        Path2 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(120.211, 59.788),
                                new Pose(86.663, 53.536),
                                new Pose(94.118, 104.336)
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .build();

        Path3 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(94.118, 104.336),
                                new Pose(90.000, 64.087),
                                new Pose(130.000, 66.041)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(20))
                .build();

        Path4 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(130.000, 66.041),
                                new Pose(90.000, 63.891),
                                new Pose(94.118, 104.336)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(20), Math.toRadians(0))
                .build();

        Path5 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(94.118, 104.336),
                                new Pose(90.000, 64.232),
                                new Pose(130.000, 66.041)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(20))
                .build();

        Path6 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(130.000, 66.041),
                                new Pose(90.000, 63.891),
                                new Pose(94.118, 104.336)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(20), Math.toRadians(0))
                .build();

        Path7 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(94.118, 104.336),
                                new Pose(90.000, 64.232),
                                new Pose(130.000, 66.041)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(20))
                .build();

        Path8 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(130.000, 66.041),
                                new Pose(90.000, 63.891),
                                new Pose(94.118, 104.336)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(20), Math.toRadians(0))
                .build();

        Path9 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(94.118, 104.336),
                                new Pose(89.000, 80.890),
                                new Pose(120.000, 83.821)
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .build();

        Path10 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(120.000, 83.821),
                                new Pose(89.000, 80.890),
                                new Pose(94.118, 104.336)
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .build();

        Path11 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(94.118, 104.336),
                                new Pose(84.000, 30.090),
                                new Pose(120.000, 35.560)
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .build();

        Path12 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(120.000, 35.560),
                                new Pose(84.000, 30.090),
                                new Pose(94.118, 104.336)
                        )
                )
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .build();

        Path13 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(94.118, 104.336), new Pose(130.000, 104.336))
                )
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .build();
    }
}
