package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.mechanisms.Fred;
import org.firstinspires.ftc.teamcode.mechanisms.Fred.InstantTask;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;

public class TaskTest extends LinearOpMode {


    @Override
    public void runOpMode() throws InterruptedException {

        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);


        Fred fred = new Fred();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) {
                fred.addTask(new InstantTask(() -> intake.intakeMotor.setPower(1)));
            }
        }

    }
}
