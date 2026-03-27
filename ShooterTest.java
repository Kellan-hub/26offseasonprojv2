package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.Context;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;
import org.firstinspires.ftc.teamcode.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Config
@TeleOp(group="testing")
public class ShooterTest extends LinearOpMode {

    Shooter shooter;
    Intake intake;
    Transfer transfer;
    Turret turret;
    Follower follower;


    public static double intakePower = 1;
    public static double transferPower = 0.5;
    public static double shootingPower = 1;

    public static double RPM = 3200;

    public static double hoodAngle = 0;

    public static int hardstopDelay = 500;


    public static boolean shooterOn = false;
    public static boolean intakeOn = false;
    public static boolean transferOn = false;
    public static boolean load = false;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        turret = new Turret(hardwareMap);

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(72, 72,0));

        ElapsedTime hardstopTimer = new ElapsedTime();

        waitForStart();

        follower.startTeleopDrive();

        while (opModeIsActive()) {
            follower.update();
            follower.setTeleOpDrive(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    true
            );

            shooter.targetRPM = RPM;
            shooter.hoodServo.setPosition(Shooter.setHood(Shooter.calculateProportionalHood(hoodAngle, RPM, shooter.RPM)));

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
                intake.intakeMotor.setPower(intakePower);
                transfer.transferMotor.setPower(transferPower);
                transfer.closeHardstop();
            } else {
                intake.intakeMotor.setPower(0);
                transfer.transferMotor.setPower(0);
            }

            if (load) {
                transfer.openHardstop();
                if (hardstopTimer.milliseconds() >= hardstopDelay) {
                    transfer.transferMotor.setPower(shootingPower);
                    intake.intakeMotor.setPower(shootingPower);
                }
            }

            if (shooterOn) {
                shooter.updatePID();

            } else {
                shooter.rightShooterMotor.setPower(0);
                shooter.leftShooterMotor.setPower(0);
            }


            shooter.updateRPM();

            telemetry.addData("flywheel RPM", shooter.RPM);
            telemetry.addData("target RPM", shooter.targetRPM);
            telemetry.addData("Shooter Power", shooter.rightShooterMotor.getPower());
            telemetry.addData("robotX", follower.getPose().getX());
            telemetry.addData("robotY", follower.getPose().getY());
            telemetry.addData("robotH", Math.toDegrees(follower.getPose().getHeading()));
            telemetry.addData("Distance", follower.getPose().distanceFrom(Context.getGoal()));
            telemetry.update();

            
        }

    }
}
