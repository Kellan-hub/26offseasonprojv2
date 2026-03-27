package org.firstinspires.ftc.teamcode.Teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.Camera;
import org.firstinspires.ftc.teamcode.mechanisms.Context;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;
import org.firstinspires.ftc.teamcode.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.List;

@Config
@TeleOp(name = "oldTeleop", group = "TeleOp")
public class Teleop extends LinearOpMode {

    /* ================= CONFIG ================= */
    public static boolean robotCentric = true;
    public static double slowMultiplier = 0.5;
    public static double farshootingspeed = 0.8;
    public static double turningMultiplier = 1;
    public static double shootingDelay = 50;
    public static double zoneTolerance = 12;
    /* ================= PEDRO ================= */
    Follower follower;

    /* ================= MECHANISMS ================= */
    Intake intake;
    Transfer transfer;
    Shooter shooter;
    Turret turret;
    Camera camera;


    enum ShooterState {ON, OFF}
    ShooterState shooterState = ShooterState.OFF;

    boolean shooterOff = false;
    boolean manualShooting = false;
    double manualRPM = 2500;

    boolean manualAiming = false;

    boolean slowMode = false;
    boolean load = false;
    double distance = 0;
    double effectiveDistance = 0;
    ElapsedTime shootingTimer = new ElapsedTime();


    @Override
    public void runOpMode() throws InterruptedException {

        /* ================= INIT ================= */
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
        camera = new Camera(hardwareMap);

        Context.setAutoMode(false);


        /* ================= PEDRO SETUP ================= */

        follower = Constants.createFollower(hardwareMap);
        follower.setPose(new Pose(Context.getX(), Context.getY(), Context.getRobotH()));
        follower.update();

        /* ================= BULK CACHING ================= */
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        Gamepad prev1 = new Gamepad();
        Gamepad curr1 = new Gamepad();

        Gamepad prev2 = new Gamepad();
        Gamepad curr2 = new Gamepad();

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        waitForStart();
        follower.startTeleopDrive(true);

        while (opModeIsActive()) {

            for (LynxModule hub : hubs) hub.clearBulkCache();

            prev1.copy(curr1);
            curr1.copy(gamepad1);

            prev2.copy(curr2);
            curr2.copy(gamepad2);

            follower.update();
            Pose pose = follower.getPose();
            boolean robotNearZone = Shooter.robotNearZone(pose, zoneTolerance);

            /* ================= Drivetrain ================= */
            if (curr1.optionsWasPressed()) slowMode = !slowMode;

            if (curr1.xWasPressed()) {
                if (Context.getAlliance() == 6) {
                    follower.setPose(new Pose(11, 9, Math.toRadians(0)));
                } else if (Context.getAlliance() == 7) {
                    follower.setPose(new Pose(135, 7, Math.toRadians(180)));
                }
            }

            if (curr1.yWasPressed()) {
                follower.setPose(new Pose(72, 72, Math.toRadians(0)));
            }




            if (!slowMode) follower.setTeleOpDrive(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x * turningMultiplier,
                    robotCentric
            );
            else follower.setTeleOpDrive(
                    -gamepad1.left_stick_y * slowMultiplier,
                    -gamepad1.left_stick_x * slowMultiplier,
                    -gamepad1.right_stick_x * slowMultiplier * turningMultiplier,
                    robotCentric
            );


            /* ================= Intake ================= */
            boolean intakePressed = curr1.left_trigger > 0.6;

            if (intakePressed) {
                intake.intakeMotor.setPower(1);
                transfer.transferMotor.setPower(Transfer.transferPower);
                transfer.closeHardstop();
            } else if (curr1.dpad_down) {
                intake.intakeMotor.setPower(-1);
                transfer.transferMotor.setPower(-1);
            } else {
                intake.intakeMotor.setPower(0);
                transfer.transferMotor.setPower(0);
            }



            if (curr2.aWasPressed()) {
                manualShooting = !manualShooting;
            }
            if (curr2.yWasPressed()) {
                manualAiming = !manualAiming;
            }
            if (curr2.bWasPressed()) {
                shooterOff = !shooterOff;
            }

            if (curr2.dpadDownWasPressed()) {
                Shooter.RPMoffset -= 10;
            }
            if (curr2.dpadUpWasPressed()) {
                Shooter.RPMoffset += 10;
            }
            if (curr2.dpadLeftWasPressed()) {
                Turret.targetOffset -= 2;
            }
            if (curr2.dpadRightWasPressed()) {
                Turret.targetOffset += 2;
            }


            /* ================= Shooter ================= */
            boolean shootPressed = curr1.right_trigger > 0.6 && prev1.right_trigger <= 0.6;
            boolean shootReleased = curr1.right_trigger <= 0.6 && prev1.right_trigger > 0.6;




            distance = pose.distanceFrom(Context.getRegressionGoal());
            Vector velocity = follower.getVelocity();

            if (robotNearZone) {
                if (!intakePressed) {
                    transfer.openHardstop();
                }
                if (!manualAiming) {
                    if (!load) {
                        if (distance >= 110 && camera.tagIsVisible()) {
                            turret.calculateTargetChange(camera.getTagBearing());
                        }
                    }
                    turret.calculateTargetAngle(pose, velocity);
                } else {
                    turret.setTargetAngle(180);
                }
                turret.update();
            }

            if (shootPressed) {
                turret.calculateTargetAngle(pose);
                turret.startReadyTimer();
                turret.update();
                shooterState = ShooterState.ON;
                transfer.openHardstop();
                shootingTimer.reset();
            } else if (shootReleased) {
                load = false;
                shooterState = ShooterState.OFF;
            }

            if (shooterState == ShooterState.ON) {
                effectiveDistance = Shooter.calculateEffectiveDistance(pose, velocity);
                shooter.targetRPM = Shooter.calculateRPM(effectiveDistance);
                if (!robotNearZone) {
                    if (!manualAiming) {
                        if (!load) {
                            if (distance >= 110 && camera.tagIsVisible()) {
                                turret.calculateTargetChange(camera.getTagBearing());
                            }
                        }
                        turret.calculateTargetAngle(pose, velocity);
                    } else {
                        turret.setTargetAngle(180);
                    }
                    turret.update();
                }
                if (shootingTimer.milliseconds() >= shootingDelay && !load) {
                    if (distance >= 110 && camera.tagIsVisible()) {
                        if (Math.abs(camera.getTagBearing() - Turret.getCameraOffset()) < 2) {
                            load = true;
                        }
                    } else {
                        load = true;
                    }

                }
                if (load) {
                    if (distance >= 110) {
                        intake.intakeMotor.setPower(farshootingspeed);
                        transfer.transferMotor.setPower(farshootingspeed);
                    }
                    else {
                        intake.intakeMotor.setPower(1);
                        transfer.transferMotor.setPower(1);
                    }
                }
                shooter.updateHood(effectiveDistance, shooter.RPM);
            } else if (shooterState == ShooterState.OFF) {
                shooter.targetRPM = Shooter.calculateRestingRPM(pose);
                shooter.updateHood(distance);
            }

            // Y to toggle between manual and auto
            if (manualShooting) {
                // X to 2500 RPM
                if (curr2.bWasPressed()) {
                    manualRPM = 3000;
                }
                if (curr2.xWasPressed()) {
                    manualRPM = 2500;
                }
                shooter.targetRPM = manualRPM;
            } else if (shooterOff) {
                shooter.targetRPM = 0;
            }




            shooter.updateRPM();
            shooter.updatePID();


            /* ================= TELEMETRY ================= */
            telemetry.addLine("--Robot Position--");
            telemetry.addData("X", pose.getX());
            telemetry.addData("Y", pose.getY());
            telemetry.addData("distance", distance);
            telemetry.addData("Heading", Math.toDegrees(pose.getHeading()));
            telemetry.addData("Shooter RPM", shooter.RPM);
            telemetry.addData("Shooter Power", shooter.rightShooterMotor.getPower());
            telemetry.addData("Target RPM", shooter.targetRPM);
//            telemetry.addData("Ready Timer Turret", turret.readyTimer.milliseconds());
//            telemetry.addData("Ready Distance", turret.readyDistance);
//            telemetry.addData("Ready Time", (turret.readyDistance * Turret.servoRange / Turret.turretSpeed) * 1000);
            telemetry.addData("Hood Angle", shooter.hoodServo.getPosition());
            telemetry.addData("hood correction", Shooter.correction);
//            telemetry.addData("hood calculation", Shooter.calculateHood(distance));
            telemetry.addData("Turret Target",turret.getTarget());
            telemetry.addData("Turret Left Pos", turret.leftServo.getPosition());
            telemetry.addData("Turret Right Pos", turret.rightServo.getPosition());
            telemetry.addData("transfer Power", transfer.transferMotor.getPower());
            telemetry.addData("intake Power", intake.intakeMotor.getPower());
            if (camera.tagIsVisible()) {
                telemetry.addData("tag", camera.getTag().id);
                telemetry.addData("tag bearing", camera.getTagBearing());
            }
            telemetry.addData("camera change", turret.cameraChange);

            telemetry.update();

        }
    }
}

