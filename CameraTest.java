package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.Camera;

@TeleOp
public class CameraTest extends LinearOpMode {

    Camera camera;

    @Override
    public void runOpMode() throws InterruptedException {

        camera = new Camera(hardwareMap);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        waitForStart();

        while (opModeIsActive()) {
            if (camera.tagIsVisible()) {
                telemetry.addData("tag", camera.getTag().id);
                telemetry.addData("tag bearing", camera.getTagBearing());
            } else {
                telemetry.addLine("no tag");
            }
            telemetry.update();
        }
    }


}
