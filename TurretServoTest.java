package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@TeleOp(group="testing")
public class TurretServoTest extends LinearOpMode {

    public static double leftpos = 0;
    public static double rightpos = 0;

    public static boolean combined = true;
    public static double offset = 0.024;
    public static double pos = 0;

    Servo left;
    Servo right;

    @Override
    public void runOpMode() throws InterruptedException {
        left = hardwareMap.get(Servo.class, "TurretL");
        right = hardwareMap.get(Servo.class, "TurretR");

        waitForStart();

        while (opModeIsActive()) {
            if (combined) {
                left.setPosition(pos+offset);
                right.setPosition(pos);
            } else {
                left.setPosition(leftpos);
                right.setPosition(rightpos);
            }


        }


    }
}
