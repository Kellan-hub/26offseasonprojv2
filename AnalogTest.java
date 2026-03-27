package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

@Config
@TeleOp(group="testing")
public class AnalogTest extends LinearOpMode {

    public static double power;

    CRServo servo;
    AnalogInput servoFeedback;

    @Override
    public void runOpMode() {

        servo = hardwareMap.get(CRServo.class, "servo");
        servoFeedback = hardwareMap.get(AnalogInput.class, "servoFeedback");

        waitForStart();

        while (opModeIsActive()) {

            servo.setPower(power);

            double voltage = servoFeedback.getVoltage();
            double position = voltage / servoFeedback.getMaxVoltage();

            telemetry.addData("Analog Voltage", voltage);
            telemetry.addData("Normalized Position", position);

            telemetry.update();
        }
    }
}

