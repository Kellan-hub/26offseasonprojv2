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

import javax.xml.xpath.XPathConstants;

@Autonomous(preselectTeleOp = "TeleOp")
@Configurable
public class Blue18Close extends OpMode {

    private TelemetryManager panelsTelemetry;
    public Follower follower;

    private int pathState = 0;
    private Paths paths;

    private Fred fred;
    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;
    private Turret turret;
    private Camera camera;

    private final ElapsedTime shootingTime = new ElapsedTime();
    private final ElapsedTime spinupTime = new ElapsedTime();
    private final ElapsedTime intakeGateTime = new ElapsedTime();
    private final ElapsedTime gateTime = new ElapsedTime();
    private final ElapsedTime spinup1Time = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopTime = 0;

    private static final long SHOOTING_MS = 100;
    private static final long SPINUP_MS = 400;
    private static final long GATEOPEN_MS = 800;
    private static final long SPINUP1_MS = 1200;

    private static final int WAIT_GATE_1 = 30;
    private static final int WAIT_GATE_2 = 40;
    private static final int WAIT_GATE_3 = 50;
    private static final int WAIT_GATE_4 = 60;
    private static final int WAIT_GATE_5 = 70;
    private static final int WAIT_GATE_6 = 80;
    private static final int WAIT_GATE_7 = 90;
    public static boolean tracking = false;

    double distance = 0;

    @Override
    public void init() {

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(17.4879, 122.2365, Math.toRadians(-37)));
        follower.pathConstraints.setBrakingStrength(0.7);
        paths = new Paths(follower);

        fred = new Fred();
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
        camera = new Camera(hardwareMap);
        Context.setAutoMode(true);


        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        panelsTelemetry.debug("Status", "Initialized");
        panelsTelemetry.update(telemetry);
        loopTimer.reset();

    }

    @Override
    public void loop() {

        loopTime = loopTimer.milliseconds();
        loopTimer.reset();

        follower.update();
        Pose pose = follower.getPose();
        Vector velocity = new Vector(0, 0);

        Context c = new Context(7);
        c.update(pose.getX(), pose.getY(), pose.getHeading(), 0);

        pathState = autonomousPathUpdate();

        fred.update();

        distance = pose.distanceFrom(Context.getGoal());
        if (distance > 30) {
            if (camera.tagIsVisible()) {
                turret.calculateTargetChange(camera.getTagBearing());
                turret.calculateTargetAngle(pose, velocity);
                turret.update();
            } else {
                turret.calculateTargetAngle(pose, velocity);
                turret.update();
            }
        }
        double effectiveDistance = Shooter.calculateEffectiveDistance(pose, velocity);


        turret.update();
        if (pathState >= 15 && pathState <= 17 || pathState == 13) {
            shooter.targetRPM = 2300;
        }
        else {
            shooter.targetRPM = 2700;
        }
        if (pathState == 0 || pathState == 303 || pathState == 304) {
            shooter.updateHood(effectiveDistance, shooter.RPM-400);
        }
        shooter.updateHood(effectiveDistance, shooter.RPM-100);

        shooter.updateRPM();
        shooter.updatePID();

        telemetry.addData("X", pose.getX());
        telemetry.addData("Y", pose.getY());
        telemetry.addData("Distance", distance);
        telemetry.addData("Goal", Context.getGoal());
        telemetry.addData("Heading", Math.toDegrees(pose.getHeading()));
        telemetry.addData("looptimesms", loopTime);

        panelsTelemetry.debug("Path State", pathState);
        panelsTelemetry.update(telemetry);
    }

    public int autonomousPathUpdate() {
        switch (pathState) {

            case 0:

                follower.followPath(paths.Path1);
                shootingTime.reset();
                fred.addTask(new Fred.InstantTask(() -> {
                    transfer.openHardstop();

                }));
                shootingTime.reset();

                pathState = 303;
                break;
            case 303:
                if (!follower.isBusy()) {
                    shootingTime.reset();
                    pathState = 304;
                }
                break;
            case 304:
                if (shootingTime.milliseconds() >= 500) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        transfer.transferMotor.setPower(1);
                        intake.intakeMotor.setPower(1);
                    }));
                }
                if (shootingTime.milliseconds() >= 800) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        transfer.closeHardstop();
                    }));
                    follower.followPath(paths.Path2);
                    tracking = true;
                    fred.addTask(new Fred.InstantTask(() -> {
                        transfer.closeHardstop();
                    }));
                    pathState = 2;
                }
                break;


            case 2:
                ;
                if (!follower.isBusy()) {
                    follower.followPath (paths.Path3);
                    // tracking = true;

                    pathState = 3;
                }
                break;

            case 3:


                shootingTime.reset();
                spinupTime.reset();

                pathState = WAIT_GATE_2;

                break;

            case WAIT_GATE_2:

                if (shootingTime.milliseconds() >= 400) {

                    fred.addTask(new Fred.InstantTask(() -> {

                        intake.intakeMotor.setPower(0);
                        transfer.transferMotor.setPower(0);
                        transfer.openHardstop();
                    }));
                    pathState = 114;
                }


                break;
            case 114:
                if (!follower.isBusy()) {
                    shootingTime.reset();
                    pathState = 200;
                }
                break;
            case 200:
                if (shootingTime.milliseconds() >= 200) {

                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                    }));
                }
                if (shootingTime.milliseconds() >= 500) {

                    fred.addTask(new Fred.InstantTask(() -> {
                        transfer.closeHardstop();
                    }));
                    //tracking = false;
                    shootingTime.reset();
                    follower.followPath(paths.Path4);
                    pathState = 6;
                }
                break;

            case 6:
                ;
                if (!follower.isBusy()) {
                    intakeGateTime.reset();
                    pathState = WAIT_GATE_3;
                }
                break;

            case WAIT_GATE_3:

                if (intakeGateTime.milliseconds() >= 1500) {
                    ;
                    follower.followPath(paths.Path5);
                    shootingTime.reset();

                    pathState = 201;
                }
                break;
            case 201:
                if (shootingTime.milliseconds() >= 400) {
                    // tracking = true;
                    fred.addTask(new Fred.InstantTask(() -> {
                        intake.intakeMotor.setPower(0);
                        transfer.transferMotor.setPower(0);
                    }));
                }
                if (shootingTime.milliseconds() >= 500) {
                    // tracking = true;
                    fred.addTask(new Fred.InstantTask(() -> {
                        transfer.openHardstop();
                    }));
                    pathState = 7;
                }
                break;

            case 7:
                if (!follower.isBusy()) {

                    shootingTime.reset();
                    spinupTime.reset();
                    pathState = WAIT_GATE_4;
                }

                break;

            case WAIT_GATE_4:
                if (shootingTime.milliseconds() >= 200) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                    }));
                }
                if (shootingTime.milliseconds() >= 500) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        transfer.closeHardstop();
                    }));
                    //tracking = false;
                    follower.followPath(paths.Path6);
                    pathState = 9;
                }
                break;


            case 9:
                ;
                if (!follower.isBusy()) {
                    intakeGateTime.reset();
                    pathState = WAIT_GATE_5;
                }
                break;

            case WAIT_GATE_5:

                if (intakeGateTime.milliseconds() >= 1500) {
                    ;
                    follower.followPath(paths.Path7);
                    shootingTime.reset();
                    pathState = 202;
                }
                break;
            case 202:
                if (shootingTime.milliseconds() >= 400) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        intake.intakeMotor.setPower(0);
                        transfer.transferMotor.setPower(0);
                    }));
                    // tracking = true;
                }
                if (shootingTime.milliseconds() >= 500) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        transfer.openHardstop();
                    }));
                    // tracking = true;
                    pathState = 10;
                }

                break;

            case 10:
                if (!follower.isBusy()) {

                    shootingTime.reset();
                    spinupTime.reset();
                    pathState = WAIT_GATE_7;
                }
                break;


            case WAIT_GATE_7:
                if (shootingTime.milliseconds() >= 200) {

                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                    }));
                }
                if (shootingTime.milliseconds() >= 500) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        transfer.closeHardstop();
                    }));
                    //tracking = false;
                    follower.followPath(paths.Path6);
                    pathState = 100;
                }
                break;

            case 100:

                if (!follower.isBusy()) {
                    shootingTime.reset();
                    pathState = 204;
                }
                break;
            case 204:
                if (shootingTime.milliseconds() >= 1500) {
                    follower.followPath(paths.Path7);
                }
                if (shootingTime.milliseconds() >= 2200) {
                    // tracking = true;
                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(0);
                        transfer.transferMotor.setPower(0);
                        transfer.openHardstop();
                    }));
                    pathState = 101;
                }
                break;

            case 101:
                if (!follower.isBusy()) {

                    shootingTime.reset();
                    spinupTime.reset();
                    pathState = 103;
                }
                break;

            case 103:
                if (shootingTime.milliseconds() >= 200) {

                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                    }));
                }
                if (shootingTime.milliseconds() >= 500) {
                    fred.addTask(new Fred.InstantTask(() -> {

                        transfer.closeHardstop();
                    }));
                    //tracking = false;
                    follower.followPath(paths.Path10);
                    pathState = 13;
                }
                break;

            case 13:

                if (!follower.isBusy()) {
                    follower.followPath(paths.Path11);
                    shootingTime.reset();
                    pathState = 17;
                    //tracking = true;
                }
                break;
            case 17:
                if (shootingTime.milliseconds() >= 400) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        intake.intakeMotor.setPower(0);
                        transfer.transferMotor.setPower(0);
                        transfer.openHardstop();
                        ;
                    }));
                    pathState = 16;
                }

                break;


            case 16:
                if (!follower.isBusy()) {
                    shootingTime.reset();
                    pathState = 205;
                }
                break;
            case 205:
                if (shootingTime.milliseconds() >= 200) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                    }));
                    Context.setAutoMode(false);
                }
                if (shootingTime.milliseconds() >= 800) {
                    requestOpModeStop();
                }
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
        public PathChain Path13;

        public Paths(Follower follower) {
            Path1 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(17.4879, 122.2365),

                                    new Pose(57.933, 81.699)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(-37.27), Math.toRadians(300))
                    .build();

            Path2 = follower.pathBuilder().addPath(
                            new BezierCurve(
                                    new Pose(57.933, 81.699),
                                    new Pose(41.085, 60.760),
                                    new Pose(11, 62)
                            )
                    ).setTangentHeadingInterpolation()

                    .build();

            Path3 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(11, 62),

                                    new Pose(55, 76)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(-180), Math.toRadians(-160))
                    .build();
            Path4 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(55, 76),

                                    new Pose(12.3, 60.5)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(-160), Math.toRadians(160))
                    .build();

            Path5 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(12.3, 60.5),

                                    new Pose(55, 76)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(160), Math.toRadians(-160))
                    .build();

            Path6 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(55, 76),

                                    new Pose(12.5, 61)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(-160), Math.toRadians(160))
                    .build();

            Path7 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(12.5, 61),

                                    new Pose(55, 76)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(160), Math.toRadians(-160))
                    .build();

            Path8 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(55, 76),

                                    new Pose(11.5, 61)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(-160), Math.toRadians(160))
                    .build();

            Path9 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(11.5, 61),

                                    new Pose(55, 76)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(160), Math.toRadians(-160))
                    .build();

            Path10 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(55, 76),

                                    new Pose(17, 84.909)
                            )
                    ).setTangentHeadingInterpolation()
                    .build();

            Path11 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(17, 84.909),

                                    new Pose(58.365, 101.519)
                            )
                    ).setTangentHeadingInterpolation()
                    .setReversed()
                    .build();

            Path12 = follower.pathBuilder().addPath(
                            new BezierCurve(
                                    new Pose(55, 76),
                                    new Pose(46.446, 39.326),
                                    new Pose(12.324, 34.669)
                            )
                    ).setTangentHeadingInterpolation()
                    .build();

            Path13 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(12.324, 34.669),

                                    new Pose(58.365, 101.519)
                            )
                    ).setTangentHeadingInterpolation()
                    .setReversed()
                    .build();
        }
    }



}
