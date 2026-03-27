package org.firstinspires.ftc.teamcode.mechanisms;


import android.util.Size;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Vector;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;

@Config
public class Camera{


    AprilTagProcessor tagProcessor;
    public VisionPortal visionPortal;


    public Camera(HardwareMap HWMap) { //Sets up the hardware mapping for the camera
        tagProcessor = new AprilTagProcessor.Builder()
                .setLensIntrinsics(908.934,908.934,666.285,355.469)//Needs to be change to new camera
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .build();

        visionPortal = new VisionPortal.Builder()
                .addProcessor(tagProcessor)
                .setCamera(HWMap.get(WebcamName.class, "Webcam"))
                .setCameraResolution(new Size(1280, 720))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .build();
    }

    public ArrayList<AprilTagDetection> getTags() { //returns the detected value or returns an empty arrayList of Detections
        if (!tagProcessor.getDetections().isEmpty()) {
            return tagProcessor.getDetections();
        }
        return new ArrayList<>();
    }

    public boolean tagIsVisible() { // return whether the correct april tag can be seen
        ArrayList<AprilTagDetection> tags = getTags();
        if (tags.isEmpty()) {
            return false;
        }
        int tagID = -1;
        if (Context.getAlliance() == 6) {
            tagID = 24;
        } else if (Context.getAlliance() == 7) {
            tagID = 20;
        }
        for (AprilTagDetection tag : tags) {
            if (tag.id == tagID) {
                return true;
            }
        }
        return false;
    }

    public AprilTagDetection getTag() { //returns the tag if it exists else null
        ArrayList<AprilTagDetection> tags = getTags();
        if (tags.isEmpty()) {
            return null;
        }
        if (!tagIsVisible()) {
            return null;
        }
        int tagID = -1;
        if (Context.getAlliance() == 6) {
            tagID = 24;
        } else if (Context.getAlliance() == 7) {
            tagID = 20;
        }
        for (AprilTagDetection tag : tags) {
            if (tag.id == tagID) {
                return tag;
            }
        }
        return null;
    }

    public double getTagBearing() { // returns the bearing of the tag else crazy large negative number
        if (tagIsVisible()) {
            if (getTag() != null) {
                try {
                    return getTag().ftcPose.bearing;
                } catch (Exception e) {
                    return 0;
                }
            }
        }
        return -1000;
    }

    public Vector calculatePosition() { //Finds the position and returns the vector from the robot to the goal
        AprilTagDetection tag;
        if (!tagIsVisible()) {
            return null;
        } else {
            tag = getTag();
        }
        double theta = 36 - tag.ftcPose.bearing + tag.ftcPose.yaw; //This needs to be changed
        double x = tag.ftcPose.range * Math.cos(Math.toRadians(theta)) + 11.3;
        double y = tag.ftcPose.range * Math.sin(Math.toRadians(theta)) + 11.25;

        return new Vector(Context.getGoal().getX() - x, Context.getGoal().getY() - y);
    }




}
