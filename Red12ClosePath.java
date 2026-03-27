package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
public class Red12ClosePath {

    public PathChain Path1;
    public PathChain Path2;
    public PathChain Path3;
    public PathChain Path4;
    public PathChain Path5;
    public PathChain Path6;
    public PathChain Path7;
    public PathChain Path8;
    public PathChain Path9;

    public Red12ClosePath(Follower follower) {
        Path1 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(122.703, 121.726), new Pose(99.061, 110.784))
                )
                .setLinearHeadingInterpolation(Math.toRadians(36), Math.toRadians(40))
                .build();

        Path2 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(99.061, 110.784),
                                new Pose(95.349, 78.350),
                                new Pose(129.541, 84.212)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(40), Math.toRadians(0))
                .build();

        Path3 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(129.541, 84.212),
                                new Pose(117.037, 77.178),
                                new Pose(129.737, 71.512)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(90))
                .build();

        Path4 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(129.737, 71.512), new Pose(99.256, 110.589))
                )
                .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(40))
                .build();

        Path5 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(99.256, 110.589),
                                new Pose(85.970, 51.777),
                                new Pose(129.346, 59.984)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(40), Math.toRadians(0))
                .build();

        Path6 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(129.346, 59.984),
                                new Pose(115.474, 66.041),
                                new Pose(129.932, 71.512)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(90))
                .build();

        Path7 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(129.932, 71.512), new Pose(99.061, 110.784))
                )
                .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(40))
                .build();

        Path8 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(99.061, 110.784),
                                new Pose(82.258, 24.619),
                                new Pose(130.518, 35.365)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(40), Math.toRadians(0))
                .build();

        Path9 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(130.518, 35.365), new Pose(99.061, 110.589))
                )
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(40))
                .build();
    }


}
