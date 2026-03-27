package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
public class Blue12FarPath {

    public PathChain Path1;
    public PathChain Path2;
    public PathChain Path3;
    public PathChain Path4;
    public PathChain Path5;
    public PathChain Path6;
    public PathChain Path7;
    public PathChain Path8;
    public PathChain Path9;

    public Blue12FarPath(Follower follower) {
        Path1 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(56.000, 8.000), new Pose(46.893, 116.841))
                )
                .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(145))
                .build();

        Path2 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(46.893, 116.841),
                                new Pose(56.076, 78.741),
                                new Pose(14.068, 84.016)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(145), Math.toRadians(180))
                .build();

        Path3 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(14.068, 84.016),
                                new Pose(29.699, 77.569),
                                new Pose(15.240, 70.535)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(90))
                .build();

        Path4 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(15.240, 70.535), new Pose(46.697, 117.232))
                )
                .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(145))
                .build();

        Path5 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(46.697, 117.232),
                                new Pose(55.881, 52.364),
                                new Pose(13.872, 59.788)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(145), Math.toRadians(180))
                .build();

        Path6 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(13.872, 59.788),
                                new Pose(25.791, 64.868),
                                new Pose(15.240, 70.535)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(90))
                .build();

        Path7 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(15.240, 70.535), new Pose(46.893, 117.232))
                )
                .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(145))
                .build();

        Path8 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(46.893, 117.232),
                                new Pose(62.524, 26.182),
                                new Pose(13.482, 36.147)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(145), Math.toRadians(180))
                .build();

        Path9 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(13.482, 36.147), new Pose(46.893, 117.232))
                )
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(145))
                .build();
    }




}
