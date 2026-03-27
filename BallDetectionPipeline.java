package org.firstinspires.ftc.teamcode.testing.EOCVPipeline;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.opencv.core.*;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvPipeline;

import java.util.ArrayList;
import java.util.List;

public class BallDetectionPipeline extends OpenCvPipeline {

    private Telemetry telemetry;

    public BallDetectionPipeline(Telemetry telemetry) {
        this.telemetry = telemetry;
    }

    @Override
    public Mat processFrame(Mat input) {

        // --------------------------
        // WARP PERSPECTIVE
        // --------------------------
        Mat h = new Mat(3, 3, CvType.CV_64F);

        double[][] hArray = {
                {1.45538818e+00,  4.74651118e-01, -1.39014816e+02},
                {-1.91056302e-02,  2.35917771e+00, -1.78695993e+02},
                {1.00860604e-04,  1.45801043e-03,  1.00000000e+00}
        };

        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) {
                h.put(r, c, hArray[r][c]);
            }
        }

        Mat warped = new Mat();
        Imgproc.warpPerspective(input, warped, h, input.size());

        // --------------------------
        // HSV CONVERSION
        // --------------------------
        Mat hsv = new Mat();
        Imgproc.cvtColor(warped, hsv, Imgproc.COLOR_RGB2HSV);

        // --------------------------
        // PURPLE + GREEN HSV RANGES
        // --------------------------
        // Tune these as needed
        Scalar purpleLowHSV  = new Scalar(125, 80, 60);
        Scalar purpleHighHSV = new Scalar(155, 255, 255);

        Scalar greenLowHSV   = new Scalar(40, 60, 60);
        Scalar greenHighHSV  = new Scalar(90, 255, 255);

        // --------------------------
        // MASKS
        // --------------------------
        Mat purpleMask = new Mat();
        Mat greenMask = new Mat();

        Core.inRange(hsv, purpleLowHSV, purpleHighHSV, purpleMask);
        Core.inRange(hsv, greenLowHSV, greenHighHSV, greenMask);

        // Combine both masks
        Mat combinedMask = new Mat();
        Core.bitwise_or(purpleMask, greenMask, combinedMask);

        // Extract colored ball regions
        Mat colorFiltered = new Mat();
        Core.bitwise_and(warped, warped, colorFiltered, combinedMask);

        // --------------------------
        // EDGE DETECTION
        // --------------------------
        Mat edges = new Mat();
        Imgproc.Canny(colorFiltered, edges, 40, 120);

        Mat dilated = new Mat();
        Imgproc.dilate(edges, dilated, new Mat(3,3, CvType.CV_8UC1));

        // --------------------------
        // FIND CONTOURS
        // --------------------------
        List<MatOfPoint> contours = new ArrayList<>();
        Mat hierarchy = new Mat();
        Imgproc.findContours(dilated, contours, hierarchy, Imgproc.RETR_LIST, Imgproc.CHAIN_APPROX_SIMPLE);

        Mat output = warped.clone();

        int found = 0;

        for (MatOfPoint contour : contours) {

            double area = Imgproc.contourArea(contour);
            if (area < 2000 || area > 20000) continue;  // tune as needed

            // Fit minimum enclosing circle (for spheres)
            Point center = new Point();
            float[] radius = new float[1];
            Imgproc.minEnclosingCircle(new MatOfPoint2f(contour.toArray()), center, radius);

            if (radius[0] < 20 || radius[0] > 100) continue;  // tune as needed

            // Draw circle
            Imgproc.circle(output, center, (int) radius[0], new Scalar(255, 0, 255), 2);
            found++;

            telemetry.addData("Sphere " + found, "Center: (%.1f, %.1f)  Radius: %.1f", center.x, center.y, radius[0]);
        }

        telemetry.addData("Spheres Detected", found);
        telemetry.update();

        return output;
    }
}
