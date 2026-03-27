package org.firstinspires.ftc.teamcode.testing;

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

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.mechanisms.Context;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;
import org.firstinspires.ftc.teamcode.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.List;

@Config
@TeleOp(name = "TeleOpTest", group = "TeleOp")
public class TeleopTest extends LinearOpMode {

    /* ================= CONFIG ================= */
    public static boolean robotCentric = true;
    public static double slowMultiplier = 0.5;
    public static double turningMultiplier = 0.7;
    public static double shootingDelay = 500;

    // ================ current limiting =================
    public static boolean enableCurrentLimit = true;

    // total current across both hubs !!(need to be tuned w/ telemetry)!!
    public static double CURRENT_ON_A = 32.0;   // turn limiting on above this
    public static double CURRENT_OFF_A = 28.0;  // turn limiting off above this

    public static double CURRENT_ALPHA = 0.25; // filter
    public static double DRIVE_SCALE_LIMIT = 0.65;
    public static double INTAKE_SCALE_LIMIT = 0.50;

    private double currentFiltA = 0.0;
    private boolean currentLimiting = false;

    /* ================= PEDRO ================= */
    Follower follower;

    /* ================= MECHANISMS ================= */
    Intake intake;
    Transfer transfer;
    Shooter shooter;
    Turret turret;


    enum ShooterState { ON, OFF}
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

            // toggle current limiting
            if (curr1.backWasPressed()) {
                enableCurrentLimit = !enableCurrentLimit;
            }

            follower.update();
            Pose pose = follower.getPose();

            // ========== Current limiting update ===========
            double totalCurrentA = 0.0;
            for (LynxModule hub : hubs) {
                totalCurrentA += hub.getCurrent(CurrentUnit.AMPS);
            }

            // low-pass filter
            if (currentFiltA == 0.0) currentFiltA = totalCurrentA;
            else currentFiltA = CURRENT_ALPHA * totalCurrentA + (1.0 - CURRENT_ALPHA) * currentFiltA;

            // hysteresis thresholds
            if (enableCurrentLimit) {
                if (!currentLimiting && currentFiltA > CURRENT_ON_A) currentLimiting = true;
                else if (currentLimiting && currentFiltA < CURRENT_OFF_A) currentLimiting = false;
            } else {
                currentLimiting = false;
            }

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

            // ====== Mode toggles =======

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
                turret.targetOffset -= 10;
            }
            if (curr2.dpadRightWasPressed()) {
                Shooter.RPMoffset += 10;
            }

            /* ================= Intake ================= */
            double intakeCmd = 0.0;
            double transferCmd = 0.0;

            boolean intakePressed = curr1.left_trigger > 0.6;

            if (intakePressed) {
                intakeCmd = 1.0;
                transferCmd = Transfer.transferPower;
                transfer.closeHardstop();
            } else if (curr1.dpad_down) {
                intakeCmd = -1.0;
                transferCmd = -1.0;
            } else {
                intakeCmd = 0.0;
                transferCmd = 0.0;
            }

            /* ================= Shooter ================= */
            boolean shootPressed = curr1.right_trigger > 0.6 && prev1.right_trigger <= 0.6;
            boolean shootReleased = curr1.right_trigger <= 0.6 && prev1.right_trigger > 0.6;

            distance = pose.distanceFrom(Context.getRegressionGoal());
            Vector velocity = follower.getVelocity();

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

                if (!manualAiming) {
                    turret.calculateTargetAngle(pose, velocity);
                    turret.update();
                } else {
                    turret.setTargetAngle(180);
                    turret.update();
                }

                if (shooter.RPMInThreshold() && turret.isReady() && shootingTimer.milliseconds() >= shootingDelay && !load) {
                    load = true;
                }

                // feeding overrides intake/transfer commands
                if (load) {
                    intakeCmd = 1.0;
                    transferCmd = 1.0;
                }

                shooter.updateHood(effectiveDistance, shooter.RPM);

            } else {    // ShooterState.OFF
                shooter.targetRPM = Shooter.calculateRestingRPM(pose);
                shooter.updateHood(distance);
            }

            // manual RPM override
            if (manualShooting) {
                if (curr2.bWasPressed()) manualRPM = 3000;
                if (curr2.xWasPressed()) manualRPM = 2500;
                shooter.targetRPM = manualRPM;
            } else if (shooterOff) {
                shooter.targetRPM = 0;
            }

            shooter.updateRPM();
            shooter.updatePID();

            // ============= Shooter Priority =============
            boolean feeding = load;

            // shooter priority window
            boolean shooterPriority = (shooterState == ShooterState.ON && !shooter.RPMInThreshold()) || feeding;
            boolean budgetActive = shooterPriority && currentLimiting;
            double driveScale = budgetActive ? DRIVE_SCALE_LIMIT : 1.0;

            // don't scale intake while feeding
            double intakeScale = (budgetActive && !feeding) ? INTAKE_SCALE_LIMIT : 1.0;

            // ================= Drivetrain ================
            double y = -gamepad1.left_stick_y;
            double x = -gamepad1.left_stick_x;
            double turn = -gamepad1.right_stick_x * turningMultiplier;

            if (slowMode) {
                y *= slowMultiplier;
                x *= slowMultiplier;
                turn *= slowMultiplier;
            }

            y *= driveScale;
            x *= driveScale;
            turn *= driveScale;

            follower.setTeleOpDrive(y, x, turn, robotCentric);

            // ======= Apply intake & transfer powers =======
            intake.intakeMotor.setPower(intakeCmd * intakeScale);
            transfer.transferMotor.setPower(transferCmd * intakeScale);

            /* ================= TELEMETRY ================= */
            telemetry.addData("X", pose.getX());
            telemetry.addData("Y", pose.getY());
            telemetry.addData("Heading", Math.toDegrees(pose.getHeading()));
            telemetry.addData("Shooter RPM", shooter.RPM);
            telemetry.addData("Shooter Power", shooter.rightShooterMotor.getPower());
            telemetry.addData("Target RPM", shooter.targetRPM);
            telemetry.addData("Ready Timer Turret", turret.readyTimer.milliseconds());
            telemetry.addData("Ready Distance", turret.readyDistance);
            telemetry.addData("Ready Time", (turret.readyDistance * Turret.servoRange / Turret.turretSpeed) * 1000);
            telemetry.addData("Hood Angle", shooter.hoodServo.getPosition());
            telemetry.addData("hood correction", Shooter.correction);
            telemetry.addData("hood calculation", Shooter.calculateHood(distance));
            telemetry.addData("transfermotorpower", transfer.transferMotor.getPower());
            telemetry.addData("intakemotorpower", intake.intakeMotor.getPower());
            telemetry.addData("EnableCurrentLimit", enableCurrentLimit);
            telemetry.addData("TotalCurrentA", totalCurrentA);
            telemetry.addData("ShooterState", shooterState);
            telemetry.addData("ShooterPriority", shooterPriority);
            telemetry.update();

        }
    }
}

