package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.Context;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Config
@TeleOp(group="testing")
public class TurretAlignParallel extends LinearOpMode {

    public static boolean manualAngle = false;
    public static boolean manualVelocity = false;
    public static boolean offset = true;
    public static double angle = 0;


    Turret turret;
    Follower follower;

    final Pose startPose = new Pose(72, 72, Math.toRadians(0));


    @Override
    public void runOpMode() throws InterruptedException {

        turret = new Turret(hardwareMap);
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startPose);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        follower.startTeleopDrive(true);

        double lastVelocityX = 0;

        waitForStart();

        while (opModeIsActive()) {
            follower.update();

            follower.setTeleOpDrive(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    true
            );

            Pose goal = Context.getGoal();

            double robotX = follower.getPose().getX();
            double robotY = follower.getPose().getY();
            double robotH = follower.getPose().getHeading();

            double vx = follower.getVelocity().getXComponent();
            double vy = follower.getVelocity().getYComponent();

            double dx = Context.getGoal().getX() - robotX;
            double dy = Context.getGoal().getY() - robotY;
            double dist = Math.hypot(dx, dy);

            double ux = dx / dist;
            double uy = dy / dist;

            double velocityY = vx * ux + vy * uy;

// Perpendicular (lateral)

            double velocityX = vx * (-uy) + vy * (ux);
            if (manualVelocity) {
                velocityX = gamepad1.left_stick_x * 10;
            }
            if (Math.abs(velocityX - lastVelocityX) < 1.5) {
                velocityX = lastVelocityX;
            } else {
                lastVelocityX = velocityX;
            }

            double goalX = Context.getGoal().getX();
            double goalY = Context.getGoal().getY();

            double distFromGoal = Math.sqrt(Math.pow((robotX - goalX), 2) + Math.pow((robotY - goalY), 2));
            double targetRPM = Shooter.calculateRPM(distFromGoal);

            double ballVelocity = Math.cos(Math.toRadians(90 - Shooter.hoodRegression(distFromGoal))) * Shooter.RPMToVelocity(targetRPM) + velocityY;

            double calcdvballVelocity = ballVelocity;

            double goalHeading = Math.atan2(goal.getY() - robotY, goal.getX() - robotX);

            double velocityOffset = Math.atan2(velocityX, ballVelocity);

            double calcedVelocity = velocityOffset;

            if (Math.abs(velocityOffset) < Math.toRadians(2)) {
                velocityOffset = 0;
            }


            double targetHeading = Math.PI - goalHeading + robotH;

            if (offset) {
                targetHeading += velocityOffset;
            }

            if (manualAngle) {
                turret.setTargetAngle(angle);
            } else {
                turret.setTargetAngle(Math.toDegrees(targetHeading));
            }
            turret.update();

            telemetry.addData("robotX", robotX);
            telemetry.addData("robotY", robotY);
            telemetry.addData("robotH", robotH);
            telemetry.addData("velocityX", vx);
            telemetry.addData("velocityY", vy);
            telemetry.addData("velocityPara", velocityX);
            telemetry.addData("dX", goal.getY() - robotY);
            telemetry.addData("dY", goal.getX() - robotX);
            telemetry.addData("goalH", Math.toDegrees(goalHeading));
            telemetry.addData("turret target", turret.getTarget());
            telemetry.addData("velocity offset", calcedVelocity);
            telemetry.addData("ball velocity", calcdvballVelocity);
            telemetry.update();
        }

    }
}
