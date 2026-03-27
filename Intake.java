package org.firstinspires.ftc.teamcode.mechanisms;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Config
@Configurable
public class Intake {

    public static double intakePower = 1;

    public static double detectionDistance = 6.5;

    public DcMotor intakeMotor;

    public DistanceSensor leftIntakeSensor;
    public DistanceSensor rightIntakeSensor;

    public Intake(HardwareMap HWMap) {
        intakeMotor = HWMap.get(DcMotor.class, "intakeMotor");
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public double getDistance() {
        return Math.min(leftIntakeSensor.getDistance(DistanceUnit.CM), rightIntakeSensor.getDistance(DistanceUnit.CM));
    }

    public boolean ballSensed() {
        return getDistance() <= detectionDistance;
    }
}