package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.Shooter;

@Config
@TeleOp(group="testing")
public class RobotTest extends LinearOpMode {

    public static double intakePower = 1;
    public static double transferPower = 0.5;

    public static double RPM = 3200;

    public static double hoodPos = 0.5;
    public static double turretPos = 0;

    public static double open = 0.5;
    public static double closed = 0.32;
    public static double transferpowerreverse = 0;
    public static int hardstopDelay = 750;

    public static boolean transferReversed = false;
    public static boolean intakeReversed = true;
    public static boolean driveReversed = false;

    public static boolean shooterOn = false;
    public static boolean intakeOn = false;
    public static boolean transferOn = false;
    public static boolean load = false;

    Servo leftTurret;
    Servo hardstop;
    Servo rightTurret;

    Shooter shooter;

    @Override
    public void runOpMode() throws InterruptedException {

        leftTurret = hardwareMap.get(Servo.class, "TurretL");
        rightTurret = hardwareMap.get(Servo.class, "TurretR");
        hardstop = hardwareMap.get(Servo.class, "hardstop");

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        shooter = new Shooter(hardwareMap);

        DcMotor transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");
        DcMotor intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");

        DcMotor frontLeftMotor = hardwareMap.dcMotor.get("fl");
        DcMotor backLeftMotor = hardwareMap.dcMotor.get("bl");
        DcMotor frontRightMotor = hardwareMap.dcMotor.get("fr");
        DcMotor backRightMotor = hardwareMap.dcMotor.get("br");

        if (driveReversed) {
            frontRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
            backRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        } else {
            frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
            backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        }

        if (transferReversed) {
            transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        } else {
            transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        }

        if (intakeReversed) {
            intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        } else {
            intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        }

        ElapsedTime hardstopTimer = new ElapsedTime();

        waitForStart();

        while (opModeIsActive()) {

            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x * 1.1;
            double rx = gamepad1.right_stick_x;

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            double frontLeftPower = (y + x + rx) / denominator;
            double backLeftPower = (y - x + rx) / denominator;
            double frontRightPower = (y - x - rx) / denominator;
            double backRightPower = (y + x - rx) / denominator;

            frontLeftMotor.setPower(frontLeftPower);
            backLeftMotor.setPower(backLeftPower);
            frontRightMotor.setPower(frontRightPower);
            backRightMotor.setPower(backRightPower);

            leftTurret.setPosition(turretPos);
            rightTurret.setPosition(turretPos);
            shooter.hoodServo.setPosition(hoodPos);
            shooter.targetRPM = RPM;

            if (gamepad1.aWasPressed()) {
                intakeOn = true;
            }
            if (gamepad1.aWasReleased()) {
                intakeOn = false;
            }

            if (gamepad1.bWasPressed()) {
                transferOn = !transferOn;
            }

            if (gamepad1.xWasPressed()) {
                load = true;
                hardstopTimer.reset();
            }
            if (gamepad1.xWasReleased()) {
                load = false;
                transferOn = true;
            }

            if (gamepad1.yWasPressed()) {
                shooterOn = !shooterOn;
            }

            if (intakeOn) {
                intakeMotor.setPower(intakePower);
                transferMotor.setPower(transferPower);
                hardstop.setPosition(closed);
            } else {
                intakeMotor.setPower(0);
                transferMotor.setPower(0);
            }

            if (load) {
                hardstop.setPosition(open);
                if (hardstopTimer.milliseconds() >= hardstopDelay) {
                    transferMotor.setPower(1);
                    intakeMotor.setPower(1);
                }
            }
//            } else if (transferOn) {
//                hardstop.setPosition(closed);
//                transferMotor.setPower(transferPower);
//                if (transferSensor.getDistance(DistanceUnit.CM) <= detectionDistance) {
//                    transferMotor.setPower(transferpowerreverse);
//                    transferOn = false;
//                }
//            } else {
//                transferMotor.setPower(0);
//            }

                if (shooterOn) {
                    shooter.updatePID();
                } else {
                    shooter.rightShooterMotor.setPower(0);
                    shooter.leftShooterMotor.setPower(0);
                }

                shooter.updateRPM();
                telemetry.addData("flywheel RPM", shooter.RPM);
                telemetry.addData("target RPM", shooter.targetRPM);
                telemetry.addData("motorpower", shooter.rightShooterMotor.getPower());

                telemetry.addData("hardstoptimer", hardstopTimer.milliseconds());
                telemetry.update();



        }
    }
}

