package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

public class Blue12FarCyclePath {

    public PathChain Path1;
    public PathChain Path2;
    public PathChain Path3;
    public PathChain Path4;
    public PathChain Path5;
    public PathChain Path6;

    public Blue12FarCyclePath(Follower follower) {
        Path1 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(60.961, 8.206),
                                new Pose(54.122, 38.491),
                                new Pose(13.286, 36.342)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(115), Math.toRadians(180))
                .build();

        Path2 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(13.286, 36.342), new Pose(61.156, 8.011))
                )
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(115))
                .build();

        Path3 = follower
                .pathBuilder()
                .addPath(new BezierLine(new Pose(61.156, 8.011), new Pose(7.620, 8.792)))
                .setLinearHeadingInterpolation(Math.toRadians(115), Math.toRadians(180))
                .build();

        Path4 = follower
                .pathBuilder()
                .addPath(new BezierLine(new Pose(7.620, 8.792), new Pose(61.156, 8.011)))
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(115))
                .build();

        Path5 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(61.156, 8.011),
                                new Pose(60.961, 31.262),
                                new Pose(4.299, 28.917)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(115), Math.toRadians(180))
                .build();

        Path6 = follower
                .pathBuilder()
                .addPath(new BezierLine(new Pose(4.299, 28.917), new Pose(61.156, 8.011)))
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(115))
                .build();
    }


}
