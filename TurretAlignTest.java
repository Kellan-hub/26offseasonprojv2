package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.Camera;
import org.firstinspires.ftc.teamcode.mechanisms.Context;
import org.firstinspires.ftc.teamcode.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Config
@TeleOp(group="testing")
public class TurretAlignTest extends LinearOpMode {

    public static boolean manual = false;
    public static double angle = 0;

    public static boolean cameraOn = true;
    public static boolean alignOn = true;


    Turret turret;
    Camera camera;
    Follower follower;

    final Pose startPose = new Pose(72, 72, Math.toRadians(90));


    @Override
    public void runOpMode() throws InterruptedException {

        turret = new Turret(hardwareMap);
        camera = new Camera(hardwareMap);
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startPose);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        FtcDashboard.getInstance().startCameraStream(camera.visionPortal, 0);
        Context c = new Context(6);

        follower.startTeleopDrive(true);

        double lastHeading = 0;
        boolean lastTagVisible = false;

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

            double goalDistance = goal.distanceFrom(follower.getPose());

            double robotX = follower.getPose().getX();
            double robotY = follower.getPose().getY();
            double robotH = follower.getPose().getHeading();

            double velocityX = follower.getVelocity().getXComponent();
            double velocityY = follower.getVelocity().getYComponent();

            if (camera.tagIsVisible()) {
                telemetry.addData("tag", camera.getTag().id);
                telemetry.addData("tag bearing", camera.getTagBearing());
            }

            if (manual) {
                turret.setTargetAngle(angle);
            } else {
                if (camera.tagIsVisible()) {
                    if (cameraOn) {
                        if (!lastTagVisible && Math.abs(follower.getHeading() - lastHeading) > 1.5) {
                            turret.setTargetAngle(turret.getTarget() - turret.calculateBearingFeedForward(camera.getTagBearing()));
                        } else {
                            turret.setTargetAngle(turret.getTarget() + turret.calculateBearingPID(camera.getTagBearing()));
                        }
                    }
                } else if (alignOn) {
                    turret.calculateTargetAngle(follower.getPose());
                }

            }
            turret.update();
            lastHeading = follower.getHeading();
            lastTagVisible = camera.tagIsVisible();

            telemetry.addData("robotX", robotX);
            telemetry.addData("robotY", robotY);
            telemetry.addData("robotH", Math.toDegrees(robotH));
            telemetry.addData("velocityX", velocityX);
            telemetry.addData("velocityY", velocityY);
            telemetry.addData("dX", goal.getY() - robotY);
            telemetry.addData("dY", goal.getX() - robotX);
            telemetry.addData("calculated target", turret.getCalculateTargetAngle(follower.getPose()));
            telemetry.addData("turret target", turret.getTarget());
            telemetry.addData("turret error", turret.getCalculateTargetAngle(follower.getPose()) - turret.getTarget());
            telemetry.update();



        }

    }
}
