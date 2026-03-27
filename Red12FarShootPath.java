package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

public class Red12FarShootPath {

    public PathChain Path1;
    public PathChain Path2;
    public PathChain Path3;
    public PathChain Path4;
    public PathChain Path5;
    public PathChain Path6;

    public Red12FarShootPath(Follower follower) {
        Path1 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(84.000, 8.000),
                                new Pose(81.085, 37.710),
                                new Pose(128.369, 35.560)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(65), Math.toRadians(0))
                .build();

        Path2 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(128.369, 35.560), new Pose(83.821, 8.011))
                )
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(65))
                .build();

        Path3 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(83.821, 8.011), new Pose(138.725, 8.011))
                )
                .setLinearHeadingInterpolation(Math.toRadians(65), Math.toRadians(0))
                .build();

        Path4 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(138.725, 8.011), new Pose(83.821, 8.011))
                )
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(65))
                .build();

        Path5 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(83.821, 8.011), new Pose(138.529, 28.917))
                )
                .setLinearHeadingInterpolation(Math.toRadians(65), Math.toRadians(0))
                .build();

        Path6 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(138.529, 28.917), new Pose(84.016, 8.011))
                )
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(65))
                .build();
    }

}
