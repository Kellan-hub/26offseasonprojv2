package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.Camera;
import org.firstinspires.ftc.teamcode.mechanisms.Context;
import org.firstinspires.ftc.teamcode.mechanisms.Fred;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;
import org.firstinspires.ftc.teamcode.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(preselectTeleOp = "TeleOp")
@Configurable
public class Red18Far extends OpMode{
    private TelemetryManager panelsTelemetry;
    public Follower follower;
    private Paths paths;


    private int pathState = 0;

    private Fred fred;
    private Intake intake;
    private Transfer transfer;
    private Camera camera;
    private Shooter shooter;
    private Turret turret;

    private final ElapsedTime shootingTime = new ElapsedTime();
    private final ElapsedTime spinupTime = new ElapsedTime();
    private final ElapsedTime intakeTime = new ElapsedTime();
    double distance = 0;
    private final ElapsedTime preloadTIme = new ElapsedTime();

    private static final long SHOOTING_MS = 300;
    private static final long SPINUP_MS = 750;
    private static final long INTAKE_MS = 2500;
    private static final long PRELOAD_MS = 2830;

    private static final int WAIT_1 = 30;
    private static final int WAIT_2 = 40;
    private static final int WAIT_3 = 50;
    private static final int WAIT_4 = 60;
    private static final int WAIT_5 = 70;
    private static final int targetRPM = 3500;


    @Override
    public void init() {
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        Context.setAutoMode(true);

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(88, 9, Math.toRadians(90)));
        paths = new Paths(follower);
        follower.pathConstraints.setBrakingStrength(0.6);
        follower.pathConstraints.setBrakingStart(0.2);




        fred = new Fred();
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
        camera = new Camera(hardwareMap);


        panelsTelemetry.debug("Status", "Initialized");
        panelsTelemetry.update(telemetry);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    }

    @Override
    public void start() {
        intakeTime.reset();
        preloadTIme.reset();
    }

    @Override
    public void loop() {
        follower.update();
        Pose pose = follower.getPose();
        Vector velocity = follower.getVelocity();
        Context c = new Context(6);
        c.update(pose.getX(), pose.getY(), pose.getHeading(), 0);
        pathState = autonomousPathUpdate();
        fred.update();
        distance = pose.distanceFrom(Context.getGoal());
        if (pathState <= 3) {
            if (camera.tagIsVisible()) {
                turret.calculateTargetChange(camera.getTagBearing());
                turret.calculateTargetAngle(pose, velocity);
                turret.update();
            }
            turret.calculateTargetAngle(pose, velocity);
            turret.update();
        }
        if (camera.tagIsVisible()) {
            turret.calculateTargetChange(camera.getTagBearing());
            turret.calculateTargetAngle(pose, velocity);
            turret.update();
        }

        double effectiveDistance = Shooter.calculateEffectiveDistance(pose, velocity);
        shooter.targetRPM = Shooter.calculateRPM(effectiveDistance)-125;
        shooter.updateHood(effectiveDistance, shooter.RPM);
        shooter.updateRPM();
        shooter.updatePID();
        telemetry.addData("X", pose.getX());

        telemetry.addData("Y", pose.getY());
        telemetry.addData("preload", intakeTime.milliseconds());
        telemetry.addData("shootertargetrpm", shooter.targetRPM);
        telemetry.addData("Heading", Math.toDegrees(pose.getHeading()));

        panelsTelemetry.debug("Path State", pathState);
        panelsTelemetry.update(telemetry);
    }

    public int autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                follower.followPath(paths.Path1);
                transfer.openHardstop();
                shootingTime.reset();
                pathState = 3;
                break;


            case 3:
                if (shootingTime.milliseconds() >= 2700) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        transfer.transferMotor.setPower(0.9);
                        intake.intakeMotor.setPower(0.9);

                    }));

                }
                if (shootingTime.milliseconds() >= 3100) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        transfer.transferMotor.setPower(1);
                        intake.intakeMotor.setPower(1);
                        transfer.closeHardstop();

                    }));
                    follower.followPath(paths.Path2);
                    pathState = 4;
                }
                break;

            case 4:
                if (!follower.isBusy()) {
                    follower.followPath(paths.Path3);
                    shootingTime.reset();
                    pathState = 5;
                }
                break;
            case 5:
                if (shootingTime.milliseconds() >= 300) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        transfer.transferMotor.setPower(0);
                        intake.intakeMotor.setPower(0);
                        transfer.closeHardstop();

                    }));
                }
                if (follower.atPose( new Pose(83, 20), 10, 3)) {
                   // follower.pausePathFollowing();
                    shootingTime.reset();
                    pathState = 6;
                }
                break;


            case 6:
                fred.addTask(new Fred.InstantTask(() -> {
                    intake.intakeMotor.setPower(0);
                    transfer.transferMotor.setPower(0);
                    transfer.openHardstop();
                }));
                if (shootingTime.milliseconds() >= 1000) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        intake.intakeMotor.setPower(0.9);
                        transfer.transferMotor.setPower(0.9);
                    }));
                }
                if (shootingTime.milliseconds() >= 1500) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                        transfer.closeHardstop();

                    }));
                    follower.followPath(paths.Path4);
                    pathState = 7;
                }
                break;

            case 7:

                if (!follower.isBusy()) {
                    shootingTime.reset();
                    pathState = 8;
                }
                break;

            case 8:
                if (shootingTime.milliseconds() >= 100) {
                    follower.followPath(paths.Path5);
                    shootingTime.reset();
                    pathState = 9;
                }
                break;
            case 9:
                if (shootingTime.milliseconds() >= 300) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        intake.intakeMotor.setPower(0);
                        transfer.transferMotor.setPower(0);
                        transfer.closeHardstop();

                    }));
                }
                if (follower.atPose( new Pose(83, 20), 10, 3)) {
                    //follower.pausePathFollowing();
                    shootingTime.reset();
                    pathState = 10;
                }
                break;

            case 10:
                fred.addTask(new Fred.InstantTask(() -> {
                    intake.intakeMotor.setPower(0);
                    transfer.transferMotor.setPower(0);
                    transfer.openHardstop();
                }));
                if (shootingTime.milliseconds() >= 1000) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        intake.intakeMotor.setPower(0.9);
                        transfer.transferMotor.setPower(0.9);
                    }));
                }
                if (shootingTime.milliseconds() >= 1500) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                        transfer.closeHardstop();
                    }));
                    follower.followPath(paths.Path11);
                    pathState = 11;
                }
                break;
            case 11:
                if (!follower.isBusy()) {
                    follower.followPath(paths.Path12);
                    shootingTime.reset();
                    pathState = 13;
                }
                break;
            case 13:
                if (shootingTime.milliseconds() >= 200) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        intake.intakeMotor.setPower(0);
                        transfer.transferMotor.setPower(0);
                        transfer.closeHardstop();

                    }));
                }
                if (follower.atPose( new Pose(83, 20), 10, 3)) {
                    //follower.pausePathFollowing();
                    shootingTime.reset();
                    pathState = 14;
                }
                break;
            case 14:
                fred.addTask(new Fred.InstantTask(() -> {
                    intake.intakeMotor.setPower(0);
                    transfer.transferMotor.setPower(0);
                    transfer.openHardstop();
                }));
                if (shootingTime.milliseconds() >= 1000) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        intake.intakeMotor.setPower(0.9);
                        transfer.transferMotor.setPower(0.9);
                    }));
                }
                if (shootingTime.milliseconds() >= 1500) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                        transfer.closeHardstop();
                    }));
                    follower.followPath(paths.Path8);
                    pathState = 16;
                }
                break;


            case 16:
                if (!follower.isBusy()) {
                    follower.followPath(paths.Path9);
                    shootingTime.reset();
                    pathState = 17;
                }
                break;
            case 17:
                if (shootingTime.milliseconds() >= 200) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        intake.intakeMotor.setPower(0);
                        transfer.transferMotor.setPower(0);
                        transfer.closeHardstop();

                    }));
                }
                if (follower.atPose( new Pose(83, 20), 5, 2)) {
                    //follower.pausePathFollowing();
                    shootingTime.reset();
                    pathState = 21;
                }
                break;
//            case 18:
//                fred.addTask(new Fred.InstantTask(() -> {
//                    intake.intakeMotor.setPower(0);
//                    transfer.transferMotor.setPower(0);
//                    transfer.openHardstop();
//                }));
//                if (shootingTime.milliseconds() >= 1000) {
//                    fred.addTask(new Fred.InstantTask(() -> {
//                        intake.intakeMotor.setPower(0.7);
//                        transfer.transferMotor.setPower(0.7);
//                    }));
//                }
//                if (shootingTime.milliseconds() >= 1500) {
//                    fred.addTask(new Fred.InstantTask(() -> {
//                        intake.intakeMotor.setPower(1);
//                        transfer.transferMotor.setPower(1);
//                        transfer.closeHardstop();
//                    }));
//                    follower.followPath(paths.Path6);
//                    pathState = 19;
//                }
//                break;
//            case 19:
//                if (!follower.isBusy()) {
//                    follower.followPath(paths.Path7);
//                    shootingTime.reset();
//                    pathState = 20;
//                }
//                break;
//            case 20:
//                if (shootingTime.milliseconds() >= 200) {
//                    fred.addTask(new Fred.InstantTask(() -> {
//                        intake.intakeMotor.setPower(0);
//                        transfer.transferMotor.setPower(0);
//                        transfer.closeHardstop();
//
//                    }));
//                }
//                if (follower.atPose( new Pose(83, 20), 5, 2)) {
//                    //follower.pausePathFollowing();
//                    shootingTime.reset();
//                    pathState = 21;
//                }
//                break;
            case 21:
                fred.addTask(new Fred.InstantTask(() -> {
                    intake.intakeMotor.setPower(0);
                    transfer.transferMotor.setPower(0);
                    transfer.openHardstop();
                }));
                if (shootingTime.milliseconds() >= 1000) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        intake.intakeMotor.setPower(0.9);
                        transfer.transferMotor.setPower(0.9);
                    }));
                }
                if (shootingTime.milliseconds() >= 1500) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                        transfer.closeHardstop();
                    }));
                    follower.followPath(paths.Path11);
                    pathState = 22;
                }
                break;
            case 22:
                if (!follower.isBusy()) {
                    follower.followPath(paths.Path12);
                    shootingTime.reset();
                    pathState = 23;
                }
                break;
            case 23:
                if (shootingTime.milliseconds() >= 300) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        intake.intakeMotor.setPower(0);
                        transfer.transferMotor.setPower(0);
                        transfer.openHardstop();
                    }));
                    pathState = 24;
                }
                break;
            case 24:
                if (follower.atPose( new Pose(83, 20), 5, 2)) {
                    //follower.pausePathFollowing();
                    shootingTime.reset();
                    pathState = 25;
                }
                break;
            case 25:
                if (shootingTime.milliseconds() >= 300) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                    }));

                }
                if (shootingTime.milliseconds() >= 600) {
                    follower.followPath(paths.Path10);
                    fred.addTask(new Fred.InstantTask(() -> {
                        intake.intakeMotor.setPower(0);
                        transfer.transferMotor.setPower(0);
                    }));
                    pathState = 30;
                    Context.setAutoMode(false);
                }
                break;

            case 30:
                if (!follower.isBusy()) {
                    requestOpModeStop();
                }
                break;



        }




        return pathState;
    }


    public static class Paths {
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


        public Paths(Follower follower) {
            Path1 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(88, 9.000),
                                    new Pose(83.594, 25.200)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(0))
                    .build();

            Path2 = follower.pathBuilder().addPath(
                            new BezierCurve(
                                    new Pose(83, 25.200),
                                    new Pose(98.683, 35.868),
                                    new Pose(127.484, 38.199)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
                    .build();

            Path3 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(127.484, 34.199),
                                    new Pose(83, 20)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
                    .build();

            Path4 = follower.pathBuilder().addPath(
                            new BezierCurve(
                                    new Pose(83, 20),
                                    new Pose(112.173, 9.888),
                                    new Pose(132.189, 8.836)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
                    .build();

            Path5 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(132.189, 8.836),
                                    new Pose(83, 20)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
                    .build();

            Path6 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(83, 20),
                                    new Pose(131.630, 25.502)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
                    .build();

            Path7 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(131.630, 25.502),
                                    new Pose(83, 20)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
                    .build();

            Path8 = follower.pathBuilder().addPath(
                            new BezierCurve(
                                    new Pose(83, 20),
                                    new Pose(120.498, 12.913),
                                    new Pose(125.989, 15.888),
                                    new Pose(129.989, 40.569)
                            )
                    ).setTangentHeadingInterpolation()
                    .build();

            Path9 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(132.989, 53.569),
                                    new Pose(83, 20)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(89), Math.toRadians(0))
                    .build();

            Path10 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(83, 20),
                                    new Pose(93.594, 40.238)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
                    .build();
            Path11 = follower.pathBuilder().addPath(
                            new BezierCurve(
                                    new Pose(83, 20),
                                    new Pose(112.173, 9.888),
                                    new Pose(120.189, 8.836)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
                    .build();

            Path12 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(120.189, 8.836),
                                    new Pose(83, 20)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
                    .build();

        }
    }
}
