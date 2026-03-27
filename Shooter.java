package org.firstinspires.ftc.teamcode.mechanisms;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.PIDFController;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.Fred.Task;

@Config
public class Shooter {

    public static double kP = 0.002;
    public static double kI = 0;
    public static double kD = 0;
    public static double kF = 0.00015;
    public static double kS = 0.12;

    public static double thresholdTol = 65;
    public static double RPMoffset = 100;

    public static double rpmAlpha = 0.2;

    public static final double motorTicksPerRevolution = 8192;
    public static final double GEAR_RATIO = 1.0;

    public static double lowHoodPosition = 0.36;
    public static double highHoodPosition = 0.7;
    public static final double lowHoodAngle = 30;
    public static final double hoodRange = 330;
    public static double hoodOffset = 0;
    public static double kC = 0.005;
    public static double kCc = 0.00006;

    public static double kR = 0.08;

    public DcMotor leftShooterMotor;
    public DcMotor rightShooterMotor;
    public Servo hoodServo;

    public double lastPosition;
    public double RPM;

    public static double correction;

    VoltageSensor batteryVoltageSensor;
    public ElapsedTime RPMTimer;

    public PIDFController PIDF;

    public double targetRPM = 0;

    public Shooter(HardwareMap HWMap) {
        leftShooterMotor = HWMap.get(DcMotor.class, "leftShooter");
        rightShooterMotor = HWMap.get(DcMotor.class, "rightShooter");
        hoodServo = HWMap.get(Servo.class, "hood");

        leftShooterMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightShooterMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        leftShooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightShooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        rightShooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        RPMTimer = new ElapsedTime();
        RPMTimer.reset();

        batteryVoltageSensor = HWMap.voltageSensor.iterator().next();

        PIDF = new PIDFController(new PIDFCoefficients(kP, kI, kD, kF));
    }

    /**
     * Returns the hood angle for a certain distance at a certain RPM
     */
    public static double calculateHood(double distance, double actualRPM) {
        double baseHood = calculateHood(distance);
        double baseRPM = calculateRPM(distance);
        double hoodSlope = 1.04 - 2 * 0.00283 * distance;
        double velSlope  = 6.03 + 2 * 0.046 * distance;
        double dVdh = velSlope / hoodSlope;
        if (Math.abs(velSlope) < 1e-3) {
            dVdh = 0;
        }
        double velError = actualRPM - baseRPM;
        double correction = kC * dVdh * velError;
        correction = Math.max(-0.18, Math.min(0, correction));
        Shooter.correction = correction;
        if (correction < 2e-2) {
            correction = 0;
        }
        return baseHood + correction;
    }

    public static double calculateProportionalHood(double baseHood, double targetRPM, double actualRPM) {
        double correction = kCc * (actualRPM - targetRPM);
        correction = Math.max(-(baseHood - (lowHoodPosition + 0.0455)), correction);
        return baseHood + correction;
    }

    public static double calculateHood(double distance) {
        double hoodAngle = hoodRegression(distance);
        return setHood(hoodAngle);
    }

    public static double hoodRegression(double distance) {
       // return 0.000173248 * distance * distance * distance + -0.0495013 * distance * distance + 5.27713 * distance - 135.92019 + hoodOffset;
        return -0.003 * distance * distance + 1.2 * distance - 28 + hoodOffset;
    }

    public static double setHood(double servoAngle) {
        return Math.min(Math.max((servoAngle / hoodRange) + lowHoodPosition, lowHoodPosition), highHoodPosition);
    }

    /**
     * Returns the RPM for a certain distance
     */
    public static    double calculateRPM(double distance) {
        return 0.0829 * distance * distance + 0.187  * distance + 2214 + RPMoffset;
    }

    public static double RPMToVelocity(double RPM) {
        return kR * RPM;
    }

    public static double calculateEffectiveDistance(Pose robotPose, Vector robotVelocity) {
        double vx = robotVelocity.getXComponent();
        double vy = robotVelocity.getYComponent();

        double dx = Context.getGoal().getX() - robotPose.getX();
        double dy = Context.getGoal().getY() - robotPose.getY();
        double dist = Math.hypot(dx, dy);

        double ux = dx / dist;
        double uy = dy / dist;

        double velocityY = vx * ux + vy * uy;
        double velocityX = vx * (-uy) + vy * (ux);

        double RPM = calculateRPM(dist);
        double vBall = Math.cos(Math.toRadians(90 - Shooter.hoodRegression(dist))) * RPMToVelocity(RPM);

        double effectivedist = dist * (vBall / (vBall + velocityY));

        if (Math.abs(effectivedist - dist) < 15) {
            effectivedist = dist;
        }
        return effectivedist;
    }

    public static double calculateRestingRPM(Pose robotPose) {
        Vector p = robotPose.getAsVector();

        Vector m1 = Context.middleTriangleVertex1.getAsVector();
        Vector m2 = Context.middleTriangleVertex2.getAsVector();
        Vector m3 = Context.middleTriangleVertex3.getAsVector();

        Vector f1 = Context.farTriangleVertex1.getAsVector();
        Vector f2 = Context.farTriangleVertex2.getAsVector();
        Vector f3 = Context.farTriangleVertex3.getAsVector();

        if (pointInTriangle(p, m1, m2, m3) || pointInTriangle(p, f1, f2, f3)) {
            return calculateRPM(robotPose.distanceFrom(Context.getGoal())) * 1;
        }

        double dMiddle = distancePointToTriangle(p, m1, m2, m3);
        double dFar = distancePointToTriangle(p, f1, f2, f3);

        double d = Math.min(dMiddle, dFar);

        double t = Math.min(d / 48.0, 1.0);

        double rpmScale = 1 - 0.2 * t * t * t;

        if (d == dFar) {
            rpmScale = 1;
        }

        return calculateRPM(robotPose.distanceFrom(Context.getGoal())) * rpmScale;
    }

    public static boolean robotNearZone(Pose robotPose, double extraDistance) {
        Vector p = robotPose.getAsVector();

        Vector m1 = Context.middleTriangleVertex1.getAsVector();
        Vector m2 = Context.middleTriangleVertex2.getAsVector();
        Vector m3 = Context.middleTriangleVertex3.getAsVector();

        Vector f1 = Context.farTriangleVertex1.getAsVector();
        Vector f2 = Context.farTriangleVertex2.getAsVector();
        Vector f3 = Context.farTriangleVertex3.getAsVector();

        double dMiddle = distancePointToTriangle(p, m1, m2, m3);
        double dFar = distancePointToTriangle(p, f1, f2, f3);

        return (pointInTriangle(p, m1, m2, m3) || dMiddle < extraDistance || pointInTriangle(p, f1, f2, f3) || dFar < extraDistance);
    }



    public static boolean pointInTriangle(Vector p, Vector a, Vector b, Vector c) {
        Vector ab = b.minus(a);
        Vector ap = p.minus(a);

        Vector bc = c.minus(b);
        Vector bp = p.minus(b);

        Vector ca = a.minus(c);
        Vector cp = p.minus(c);

        double cross1 = ab.cross(ap);
        double cross2 = bc.cross(bp);
        double cross3 = ca.cross(cp);

        boolean hasPositive = (cross1 > 0) || (cross2 > 0) || (cross3 > 0);
        boolean hasNegative = (cross1 < 0) || (cross2 < 0) || (cross3 < 0);

        return !(hasPositive && hasNegative);
    }

    public static double distancePointToTriangle(Vector p, Vector a, Vector b, Vector c) {
        if (pointInTriangle(p, a, b, c)) {
            return 0.0;
        }

        double d1 = distancePointToSegment(p, a, b);
        double d2 = distancePointToSegment(p, b, c);
        double d3 = distancePointToSegment(p, c, a);

        return Math.min(d1, Math.min(d2, d3));
    }

    private static double distancePointToSegment(Vector p, Vector a, Vector b) {
        Vector ab = b.minus(a);
        Vector ap = p.minus(a);

        double abLenSq = ab.dot(ab);
        if (abLenSq == 0) {
            // A and B are the same point
            return p.minus(a).getMagnitude();
        }

        double t = ap.dot(ab) / abLenSq;
        t = Math.max(0.0, Math.min(1.0, t));

        Vector closest = a.plus(ab.times(t));
        return p.minus(closest).getMagnitude();
    }



    public boolean RPMInThreshold() {
        return Math.abs(targetRPM - RPM) < thresholdTol;
    }

    public void updateRPM() {
        double currentTime = RPMTimer.milliseconds();

        double measuredRPM =
                ((-rightShooterMotor.getCurrentPosition() - lastPosition)
                        / motorTicksPerRevolution)
                        * GEAR_RATIO
                        * (60000 / currentTime);

        // Initialize filter on first run
        if (RPM == 0) {
            RPM = measuredRPM;
        }

        // Low-pass filter
        RPM = rpmAlpha * measuredRPM + (1 - rpmAlpha) * RPM;

        RPMTimer.reset();
        lastPosition = -rightShooterMotor.getCurrentPosition();

        PIDF.setCoefficients(new PIDFCoefficients(
                kP, kI, kD,
                (13.0 / batteryVoltageSensor.getVoltage()) * kF
        ));
    }

    public void setPower(double p) {
        leftShooterMotor.setPower(p);
        rightShooterMotor.setPower(p);
    }

    public void updatePID() {
        PIDF.setTargetPosition(targetRPM);
        PIDF.updatePosition(RPM);
        PIDF.updateFeedForwardInput(targetRPM);

        double power = PIDF.run() + (13.0 / batteryVoltageSensor.getVoltage() * kS);
        power = Math.max(-1.0, Math.min(1.0, power));

        setPower(power);
    }

    public void updateHood(double distance) {
        hoodServo.setPosition(calculateHood(distance));
    }

    public void updateHood(double distance, double actualRPM) {
        hoodServo.setPosition(calculateHood(distance, actualRPM));
    }

    public class Update implements Task {
        @Override
        public boolean run() {
            updateRPM();
            updatePID();
            return true;
        }
    }

    public Task update() {
        return new Update();
    }
}
