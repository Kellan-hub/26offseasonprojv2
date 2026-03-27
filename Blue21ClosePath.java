package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

public class Blue21ClosePath {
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

    public Blue21ClosePath(Follower follower) {
        Path1 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(29.677, 137.651),

                                new Pose(48.310, 104.206)
                        )
                ).setConstantHeadingInterpolation(Math.toRadians(270))

                .build();

        Path2 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(48.310, 104.206),
                                new Pose(44.886, 46.181),
                                new Pose(12.706, 61.544)
                        )
                ).setTangentHeadingInterpolation()

                .build();

        Path3 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(12.706, 61.544),
                                new Pose(29.115, 50.917),
                                new Pose(59.929, 77.065)
                        )
                ).setTangentHeadingInterpolation()
                .setReversed()
                .build();

        Path4 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(59.929, 77.065),
                                new Pose(30.639, 47.474),
                                new Pose(11.581, 59.819)
                        )
                ).setTangentHeadingInterpolation()

                .build();

        Path5 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(11.581, 59.819),
                                new Pose(38.213, 38.145),
                                new Pose(59.787, 76.987)
                        )
                ).setTangentHeadingInterpolation()
                .setReversed()
                .build();

        Path6 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(59.787, 76.987),
                                new Pose(38.539, 46.074),
                                new Pose(12.852, 61.006)
                        )
                ).setTangentHeadingInterpolation()

                .build();

        Path7 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(12.852, 61.006),
                                new Pose(41.905, 42.171),
                                new Pose(59.123, 77.323)
                        )
                ).setTangentHeadingInterpolation()
                .setReversed()
                .build();

        Path8 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(59.123, 77.323),

                                new Pose(24.187, 36.955)
                        )
                ).setTangentHeadingInterpolation()

                .build();

        Path9 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(24.187, 36.955),

                                new Pose(60.342, 87.290)
                        )
                ).setTangentHeadingInterpolation()
                .setReversed()
                .build();

        Path10 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(60.342, 87.290),
                                new Pose(42.223, 80.790),
                                new Pose(21.200, 84.935)
                        )
                ).setTangentHeadingInterpolation()

                .build();

        Path11 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(21.200, 84.935),
                                new Pose(45.277, 86.923),
                                new Pose(56.542, 111.374)
                        )
                ).setTangentHeadingInterpolation()
                .setReversed()
                .build();
    }
}