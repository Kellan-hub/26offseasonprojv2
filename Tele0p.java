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
@TeleOp(name = "TeleOp", group = "TeleOp")
public class Tele0p extends LinearOpMode {

    /* ================= CONFIG ================= */
    public static boolean robotCentric = true;
    public static double slowMultiplier = 0.5;
    public static double farshootingspeed = 1;
    public static double turningMultiplier = 1;

    /* ================= PEDRO ================= */
    Follower follower;

    /* ================= MECHANISMS ================= */
    Intake intake;
    Transfer transfer;
    Shooter shooter;
    Turret turret;
    Camera camera;

    boolean shooterOff = false;
    boolean manualShooting = false;
    double manualRPM = 2500;

    boolean manualAiming = false;

    boolean slowMode = false;
    boolean load = false;

    double distance = 0;
    double effectiveDistance = 0;

    double loopTime = 0;
    ElapsedTime loopTimer = new ElapsedTime();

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

        loopTimer.reset();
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
            loopTime = loopTimer.milliseconds();
            loopTimer.reset();

            for (LynxModule hub : hubs) hub.clearBulkCache();

            prev1.copy(curr1);
            curr1.copy(gamepad1);

            prev2.copy(curr2);
            curr2.copy(gamepad2);

            follower.update();
            Pose pose = follower.getPose();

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


            /* ================= Driver 2 ================= */
            if (curr2.xWasPressed()) {
                if (Context.getAlliance() == 6) {
                    Turret.redCameraOffset -= 2;
                } else if (Context.getAlliance() == 7) {
                    Turret.blueCameraOffset -= 2;
                } else {
                    Turret.redCameraOffset -= 2;
                }
            }
            if (curr2.bWasPressed()) {
                if (Context.getAlliance() == 6) {
                    Turret.redCameraOffset += 2;
                } else if (Context.getAlliance() == 7) {
                    Turret.blueCameraOffset += 2;
                } else {
                    Turret.redCameraOffset += 2;
                }
            }
            if (curr2.aWasPressed()) {
                transfer.openHardstop();
            }
            if (curr2.optionsWasPressed()) {
                turret.cameraChange = 0;
            }
            if (curr2.optionsWasPressed()) {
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

            if (shootPressed) {
                load = true;
            } else if (shootReleased) {
                load = false;
            }

            if (load) {
                if (distance >= 110) {
                    intake.intakeMotor.setPower(farshootingspeed);
                    transfer.transferMotor.setPower(farshootingspeed);
                } else {
                    intake.intakeMotor.setPower(1);
                    transfer.transferMotor.setPower(1);
                }
            }

            effectiveDistance = Shooter.calculateEffectiveDistance(pose, velocity);
            shooter.updateHood(effectiveDistance, shooter.RPM);
            shooter.targetRPM = Shooter.calculateRPM(effectiveDistance);

            if (distance > 18) {
                if (distance >= 110 && camera.tagIsVisible()) {
                    turret.calculateTargetChange(camera.getTagBearing());
                }
                turret.calculateTargetAngle(pose, velocity);
                turret.update();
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
            telemetry.addData("X", pose.getX());
            telemetry.addData("Y", pose.getY());
            telemetry.addData("distance", distance);
            telemetry.addData("Heading", Math.toDegrees(pose.getHeading()));
            telemetry.addData("Shooter RPM", shooter.RPM);
            telemetry.addData("Shooter Power", shooter.rightShooterMotor.getPower());
            telemetry.addData("Target RPM", shooter.targetRPM);
            telemetry.addData("Hood Angle", shooter.hoodServo.getPosition());
            telemetry.addData("hood correction", Shooter.correction);
            telemetry.addData("Turret Target",turret.getTarget());
            telemetry.addData("Turret Left Pos", turret.leftServo.getPosition());
            telemetry.addData("Turret Right Pos", turret.rightServo.getPosition());
            telemetry.addData("transfer Power", transfer.transferMotor.getPower());
            telemetry.addData("intake Power", intake.intakeMotor.getPower());
            if (camera.tagIsVisible()) {
                telemetry.addData("tag", camera.getTag().id);
                telemetry.addData("tag bearing", camera.getTagBearing());
                telemetry.addData("camera PID", turret.calculateBearingPID(camera.getTagBearing()));
            }
            telemetry.addData("camera target", turret.bearingPID.getTargetPosition());
            telemetry.addData("camera change", turret.cameraChange);
            telemetry.addData("looptimesms", loopTime);
            telemetry.update();

        }
    }
}

