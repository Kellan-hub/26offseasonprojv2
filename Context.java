package org.firstinspires.ftc.teamcode.mechanisms;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;

@Config
@Configurable
public class Context {

    private static double x;
    private static double y;
    private static double robotH;
    private static double turretH;

    public static Pose blueGoal = new Pose(12, 136,0);
    public static Pose redGoal = new Pose(132, 136, 0);
    public static Pose autoredgoal = new Pose(132, 136, 0);
    public static Pose autobluegoal = new Pose(10, 136, 0);
    private static boolean autoMode = false;

    public static Pose blueRegressionGoal = new Pose(12, 136,0);
    public static Pose redRegressionGoal = new Pose(132, 136, 0);

    public static final Pose middleTriangleVertex1 = new Pose(16, 128,0);
    public static final Pose middleTriangleVertex2 = new Pose(128, 128,0);
    public static final Pose middleTriangleVertex3 = new Pose(72, 72,0);

    public static final Pose farTriangleVertex1 = new Pose(48, 0,0);
    public static final Pose farTriangleVertex2 = new Pose(96, 0,0);
    public static final Pose farTriangleVertex3 = new Pose(72, 24,0);


    /**
     *
     * 6 indicates that the robot is on the red alliance,
     * and 7 indicates that the robot is on the blue alliance.
     * <p>Any other number might indicate that the robot is either on the red alliance
     * or does not have an alliance.
     *
     */
    public static int alliance;

    public Context(int a) {
        Context.alliance = a;
    }
    public Context() {

    }

    public static void setAutoMode(boolean enabled) {
        autoMode = enabled;
    }


    public void update(double x, double y, double robotH, double turretH) {
        Context.x = x;
        Context.y = y;
        Context.robotH = robotH;
        Context.turretH = turretH;
    }

    public static double getX() {
        return x;
    }

    public static double getY() {
        return y;
    }

    public static double getRobotH() {
        return robotH;
    }

    public static double getTurretH() {
        return turretH;
    }

    public static int getAlliance() {
        return alliance;
    }

    public static Pose getGoal() {


        if (autoMode && alliance == 6) {
            return autoredgoal;
        } else if (autoMode && alliance == 7) {
            return autobluegoal;
        }


        if (alliance == 6) {
            return redGoal;
        } else if (alliance == 7) {
            return blueGoal;
        }

        return redGoal;
    }

    public static Pose getRegressionGoal() {
        if (alliance == 6) {
            return redRegressionGoal;
        } else if (alliance == 7) {
            return blueRegressionGoal;
        }

        return redRegressionGoal;
    }
}
