package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

public class Red12FarPath {

    public PathChain Path1;
    public PathChain Path2;
    public PathChain Path3;
    public PathChain Path4;
    public PathChain Path5;
    public PathChain Path6;
    public PathChain Path7;
    public PathChain Path8;
    public PathChain Path9;

    public Red12FarPath(Follower follower) {
        Path1 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(91.246, 8.011), new Pose(105.900, 123.875))
                )
                .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(40))
                .build();

        Path2 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(105.900, 123.875),
                                new Pose(93.004, 76.592),
                                new Pose(130.128, 83.821)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(40), Math.toRadians(0))
                .build();

        Path3 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(130.128, 83.821),
                                new Pose(115.083, 75.615),
                                new Pose(130.128, 70.144)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(90))
                .build();

        Path4 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(130.128, 70.144), new Pose(105.900, 123.875))
                )
                .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(40))
                .build();

        Path5 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(105.900, 123.875),
                                new Pose(86.166, 50.801),
                                new Pose(129.932, 59.398)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(40), Math.toRadians(0))
                .build();

        Path6 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(129.932, 59.398),
                                new Pose(116.255, 64.673),
                                new Pose(130.128, 70.144)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(90))
                .build();

        Path7 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(130.128, 70.144), new Pose(105.900, 124.071))
                )
                .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(40))
                .build();

        Path8 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(105.900, 124.071),
                                new Pose(77.764, 25.596),
                                new Pose(130.518, 35.170)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(40), Math.toRadians(0))
                .build();

        Path9 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(130.518, 35.170), new Pose(105.900, 124.071))
                )
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(40))
                .build();
    }

}
