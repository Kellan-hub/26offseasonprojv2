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
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.Context;
import org.firstinspires.ftc.teamcode.mechanisms.Fred;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;
import org.firstinspires.ftc.teamcode.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(preselectTeleOp = "TeleOp")
@Configurable
public class Red21Close extends OpMode {

    private TelemetryManager panelsTelemetry;
    public Follower follower;

    private int pathState = 0;
    private Paths paths;

    private Fred fred;
    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;
    private Turret turret;

    private final ElapsedTime shootingTime = new ElapsedTime();
    private final ElapsedTime spinupTime = new ElapsedTime();
    private final ElapsedTime intakeGateTime = new ElapsedTime();
    private final ElapsedTime gateTime = new ElapsedTime();
    private final ElapsedTime spinup1Time = new ElapsedTime();

    private static final long SHOOTING_MS = 0;
    private static final long SPINUP_MS = 300;
    private static final long GATEOPEN_MS = 800;
    private static final long SPINUP1_MS = 1200;

    private static final int WAIT_GATE_1 = 30;
    private static final int WAIT_GATE_2 = 40;
    private static final int WAIT_GATE_3 = 50;
    private static final int WAIT_GATE_4 = 60;
    private static final int WAIT_GATE_5 = 70;
    private static final int WAIT_GATE_6 = 80;
    private static final int WAIT_GATE_7 = 90;

    double distance = 0;

    @Override
    public void init() {

        Context.setAutoMode(true);

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(111, 136, Math.toRadians(270)));

        paths = new Paths(follower);

        fred = new Fred();
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        panelsTelemetry.debug("Status", "Initialized");
        panelsTelemetry.update(telemetry);
    }

    @Override
    public void loop() {

        Pose pose = follower.getPose();
        follower.update();

        Context c = new Context(6);
        c.update(pose.getX(), pose.getY(), pose.getHeading(), 0);

        pathState = autonomousPathUpdate();

        fred.update();

        distance = pose.distanceFrom(Context.getGoal());

        turret.update();

        shooter.targetRPM = 2700;
        shooter.updateHood(distance, 2450);
        shooter.updateRPM();
        shooter.updatePID();

        telemetry.addData("X", pose.getX());
        telemetry.addData("Y", pose.getY());
        telemetry.addData("Distance", distance);
        telemetry.addData("Goal", Context.getGoal());
        telemetry.addData("Heading", Math.toDegrees(pose.getHeading()));

        panelsTelemetry.debug("Path State", pathState);
        panelsTelemetry.update(telemetry);
    }

    public int autonomousPathUpdate() {
        switch (pathState) {

            case 0:

                if (!follower.isBusy()) {


                    follower.followPath(paths.Path1);
                    turret.setTargetAngle(137);
                    turret.update();
                    transfer.openHardstop();
                    pathState = 1;


                }
                break;

            case 1:

                if (!follower.isBusy()) {
                    shootingTime.reset();
                    spinupTime.reset();

                    pathState = WAIT_GATE_1;
                }
                break;

            case WAIT_GATE_1:
                fred.addTask(new Fred.InstantTask(() -> {
                    intake.intakeMotor.setPower(1);
                    transfer.transferMotor.setPower(1);
                }));

                if (shootingTime.milliseconds() >= SPINUP_MS) {

                    transfer.transferMotor.setPower(0.6);
                    transfer.closeHardstop();
                    turret.setTargetAngle(135);


                    follower.followPath(paths.Path2);
                    pathState = 2;
                }
                break;

            case 2:
                ;
                if (!follower.isBusy()) {
                    follower.followPath(paths.Path3);
                    pathState = 3;
                }
                break;

            case 3:


                    shootingTime.reset();
                    spinupTime.reset();

                    pathState = WAIT_GATE_2;

                break;

            case WAIT_GATE_2:
                if (shootingTime.milliseconds() >= 300) {

                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(0);
                        transfer.transferMotor.setPower(0);
                        transfer.openHardstop();
                    }));
                    pathState = 114;
                }
                break;
            case 114:
                if (!follower.isBusy()) {

                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                    }));
                    shootingTime.reset();
                    pathState = 117;
                }
                break;
            case 117:

                if (
                        shootingTime.milliseconds() >= SPINUP_MS) {



                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        transfer.transferMotor.setPower(0.6);
                        transfer.closeHardstop();
                        ;
                    }));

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

                if (intakeGateTime.milliseconds() >= 1000) {
                    ;
                    follower.followPath(paths.Path5);

                    pathState = 7;
                }
                break;

            case 7:

                    shootingTime.reset();
                    spinupTime.reset();
                    pathState = WAIT_GATE_4;

                break;

            case WAIT_GATE_4:
                if (shootingTime.milliseconds() >= 500) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(0);
                        transfer.transferMotor.setPower(0);
                        transfer.openHardstop();
                    }));
                    pathState = 105;
                }
                break;
            case 105:
                if (!follower.isBusy()) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                    }));
                    shootingTime.reset();
                    pathState = 106;
                }
                break;
            case 106:

                if (shootingTime.milliseconds() >= SPINUP_MS) {



                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        transfer.transferMotor.setPower(0.6);
                        transfer.closeHardstop();
                        ;
                    }));

                    follower.followPath(paths.Path4);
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

                if (intakeGateTime.milliseconds() >= 1200) {
                    ;
                    follower.followPath(paths.Path5);
                    pathState = 10;
                }
                break;

            case 10:

                    shootingTime.reset();
                    spinupTime.reset();
                    pathState = WAIT_GATE_6;
                break;

            case WAIT_GATE_6:
                if (shootingTime.milliseconds() >= 500) {

                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(0);
                        transfer.transferMotor.setPower(0);
                        transfer.openHardstop();
                    }));
                    pathState = 107;
                }
                break;
            case 107:
                if (!follower.isBusy()) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                    }));
                    shootingTime.reset();
                    pathState = 108;
                }
                break;
            case 108:

                if (shootingTime.milliseconds() >= SPINUP_MS ) {



                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        transfer.transferMotor.setPower(0.6);
                        transfer.closeHardstop();
                        ;
                    }));

                    follower.followPath(paths.Path4);
                    pathState = 11;
                }
                break;

            case 11:

                if (!follower.isBusy()) {
                    intakeGateTime.reset();
                    pathState = 25;
                }
                break;

            case 25:

                if (intakeGateTime.milliseconds() >= 1000) {
                    ;
                    follower.followPath(paths.Path5);
                    pathState = 12;
                }
                break;

            case 12:

                    shootingTime.reset();
                    spinupTime.reset();
                    pathState = WAIT_GATE_7;

                break;

            case WAIT_GATE_7:
                if (shootingTime.milliseconds() >= 500) {

                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(0);
                        transfer.transferMotor.setPower(0);
                        transfer.openHardstop();
                    }));
                    shootingTime.reset();
                    pathState = 109;
                }
                break;
            case 109:
                if (!follower.isBusy()) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                    }));
                    shootingTime.reset();
                    pathState = 110;
                }
                break;
            case 110:

                if (
                        shootingTime.milliseconds() >= SPINUP_MS) {



                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        transfer.transferMotor.setPower(0.6);
                        transfer.closeHardstop();
                        ;
                    }));

                    follower.followPath(paths.Path4);
                    pathState = 100;
                }
                break;
            case 100:

                if (!follower.isBusy()) {
                    intakeGateTime.reset();
                    pathState = 101;
                }
                break;

            case 101:

                if (intakeGateTime.milliseconds() >= 1200) {
                    ;
                    follower.followPath(paths.Path5);
                    pathState = 102;
                }
                break;

            case 102:

                    shootingTime.reset();
                    spinupTime.reset();
                    pathState = 103;
                break;

            case 103:
                if (shootingTime.milliseconds() >= 500) {

                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(0);
                        transfer.transferMotor.setPower(0);
                        transfer.openHardstop();
                    }));
                    pathState = 111;
                }
                break;
            case 111:
                if (!follower.isBusy()) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                    }));
                    shootingTime.reset();
                    pathState = 112;
                }
                break;
            case 112:

                if (
                        shootingTime.milliseconds() >= SPINUP_MS) {



                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        transfer.transferMotor.setPower(0.6);
                        transfer.closeHardstop();
                        ;
                    }));

                    follower.followPath(paths.Path6);
                    pathState = 13;
                }
                break;

            case 13:

                if (!follower.isBusy()) {
                    follower.followPath(paths.Path7);
                    fred.addTask(new Fred.InstantTask(() -> {
                        turret.setTargetAngle(145);
                        turret.update();
                        ;
                    }));
                    shootingTime.reset();

                    pathState = 15;
                }
                break;

            case 15: {

                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(0);
                        transfer.transferMotor.setPower(0);
                        transfer.openHardstop();
                    }));
                if (shootingTime.milliseconds() >= 500) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                    }));
                }
                    pathState = 113;
                }
                break;
            case 113:
                if (!follower.isBusy()) {
                    fred.addTask(new Fred.InstantTask(() -> {
                        ;

                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                        shootingTime.reset();
                    }));
                    pathState = 16;
                }
                break;
            case 16:
                if (shootingTime.milliseconds() >= 800) {
                    Context.setAutoMode(false);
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

        public Paths(Follower follower) {
            Path1 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(111.000, 136.000),

                                    new Pose(87.581, 80.330)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(270), Math.toRadians(0))

                    .build();

            Path2 = follower.pathBuilder().addPath(
                            new BezierCurve(
                                    new Pose(87.581, 80.330),
                                    new Pose(90.683, 60.276),
                                    new Pose(124.666, 58.970)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))

                    .build();

            Path3 = follower.pathBuilder().addPath(
                            new BezierCurve(
                                    new Pose(120.666, 58.970),
                                    new Pose(101.818, 65.625),
                                    new Pose(87.581, 80.000)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))

                    .build();

            Path4 = follower.pathBuilder().addPath(
                            new BezierCurve(
                                    new Pose(87.581, 80.000),
                                    new Pose(99.591, 58.910),
                                    new Pose(128, 59.2)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(30), 1, 0.2)

                    .build();

            Path5 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(128, 59.2),

                                    new Pose(87.581, 80.330)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(30), Math.toRadians(0), 0.4)

                    .build();

            Path6 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(87.581, 80.330),

                                    new Pose(116.843, 83.441)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))

                    .build();

            Path7 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(116.843, 83.441),

                                    new Pose(89.426, 100.607)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))
                    .build();
        }
    }

}
