package org.firstinspires.ftc.teamcode.mechanisms;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.PIDFController;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
public class Turret {

    public static double offset = 0.04;

    public static double targetOffset = 0;
    public static double blueCameraOffset = 0;
    public static double redCameraOffset = 8;

    public static double kP = 0.067;
    public static double kI = 0;
    public static double kD = 0;
    public static double kF = 0;

    public PIDFController bearingPID;

    public Servo leftServo;
    public Servo rightServo;

    public ElapsedTime readyTimer;
    public double readyDistance;

    static double target;
    public double cameraChange;

    public static double servoRange = 360;
    /**
     * degrees per second
     */
    public final static double turretSpeed = 360;

    public Turret(HardwareMap HWMap) {
        leftServo = HWMap.get(Servo.class, "TurretL");
        rightServo = HWMap.get(Servo.class, "TurretR");

        readyTimer = new ElapsedTime();
        bearingPID = new PIDFController(new PIDFCoefficients(kP, kI, kD, 0));
    }


    public void setPosition(double angle) {
        leftServo.setPosition((angle / servoRange) + offset);
        rightServo.setPosition(angle / servoRange);
    }

    public void calculateTargetAngle(Pose robotPose) {
        double goalHeading = Math.atan2(Context.getGoal().getY() - robotPose.getY(), Context.getGoal().getX() - robotPose.getX());
        double targetHeading = (robotPose.getHeading() + Math.PI) - goalHeading;

        setTargetAngle(Math.toDegrees(targetHeading));
    }

    public double getCalculateTargetAngle(Pose robotPose) {
        double goalHeading = Math.atan2(Context.getGoal().getY() - robotPose.getY(), Context.getGoal().getX() - robotPose.getX());
        return getNormTargetAngle(Math.toDegrees(robotPose.getHeading() + Math.PI) - goalHeading);
    }

    public void calculateTargetAngle(double tagBearing) {
        setTargetAngle(getTarget() + calculateBearingPID(tagBearing) + getCameraOffset());
    }

    public double calculateBearingPID(double bearing) {
        bearingPID.setTargetPosition(getCameraOffset());
        bearingPID.setCoefficients(new PIDFCoefficients(kP, kI, kD, 0));
        bearingPID.updatePosition(bearing);
        return bearingPID.run();
    }

    public static double getCameraOffset() {
        if (Context.getAlliance() == 6) {
            return redCameraOffset;
        } else if (Context.getAlliance() == 7) {
            return blueCameraOffset;
        } else {
            return redCameraOffset;
        }
    }

    public void calculateTargetChange(double bearing) {
        if (Math.abs(bearing) < 32) cameraChange += calculateBearingPID(bearing);
    }

    public double calculateBearingFeedForward(double bearing) {
        return kF * bearing;
    }


    public void calculateTargetAngle(Pose robotPose, Vector robotVelocity) {
        double vx = robotVelocity.getXComponent();
        double vy = robotVelocity.getYComponent();

        double dx = Context.getGoal().getX() - robotPose.getX();
        double dy = Context.getGoal().getY() - robotPose.getY();
        double dist = Math.hypot(dx, dy);

        double ux = dx / dist;
        double uy = dy / dist;

        double velocityY = vx * ux + vy * uy;
        double velocityX = vx * (-uy) + vy * (ux);

        double targetRPM = Shooter.calculateRPM(dist);

        double ballVelocity = Math.cos(Math.toRadians(90 - Shooter.hoodRegression(dist))) * Shooter.RPMToVelocity(targetRPM) + velocityY;

        double velocityOffset = Math.atan2(velocityX, ballVelocity);

        if (Math.abs(velocityOffset) < Math.toRadians(2)) {
            velocityOffset = 0;
        }

        double goalHeading = Math.atan2(dy, dx);
        double targetHeading = (robotPose.getHeading() + Math.PI) - goalHeading;
        targetHeading += velocityOffset;

        setTargetAngle(Math.toDegrees(targetHeading) + targetOffset + cameraChange);
    }

    public void update() {
        if (Math.abs(leftServo.getPosition() - (target / servoRange)) > (1.0 / servoRange)) {
            setPosition(target);
        }
    }

    public void startReadyTimer() {
        readyTimer.reset();
        readyDistance = Math.abs(leftServo.getPosition() - target);
    }
    public boolean isReady() {
        return (readyTimer.milliseconds() >= (readyDistance / turretSpeed) * 1000);
    }

    public void setTargetAngle(double t) {
        if (t < 0) {
            t += 360;
        }

        t = Math.max(0, Math.min(servoRange, t));
        target = t;

    }

    public double getNormTargetAngle(double t) {
        if (t < 0) {
            t += 360;
        }

        t = Math.max(0, Math.min(servoRange, t));
        return t + targetOffset;
    }

    public double getTarget() {
        return target;
    }
}
