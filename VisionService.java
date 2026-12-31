package org.firstinspires.ftc.teamcode.Services;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.Autonomous.BlueStateMachineAuto;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.Config.VisionConfig;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvWebcam;

public class VisionService {
    private VisionPortal portal;
    private AprilTagProcessor processor;

    // Smoothing state
    private double lastDistanceIn = Double.NaN;
    Mat hierarchy = new Mat();
    Mat hsvMat = new Mat();
    Mat redMask = new Mat();
    Mat blueMask = new Mat();
    Mat yellowMask = new Mat();
    Mat contoursOnFrameMat = new Mat();

    List<MatOfPoint> PollenContoursList = new ArrayList<>();
    List<MatOfPoint> RedContoursList = new ArrayList<>();
    List<MatOfPoint> BlueContoursList = new ArrayList<>();

    volatile int numContoursFound = 0;
    volatile double maxPollenContourArea = 0;
    volatile double maxBlueContourArea = 0;
    volatile double maxRedContourArea = 0;

    // HSV Thresholds: Scalar(Hue [0-180], Saturation [0-255], Value [0-255])
    Scalar lowerRed = new Scalar(0, 120, 70);
    Scalar upperRed = new Scalar(10, 255, 255);

    Scalar lowerBlue = new Scalar(100, 150, 70);
    Scalar upperBlue = new Scalar(130, 255, 255);

    Scalar lowerYellow = new Scalar(20, 100, 100);
    Scalar upperYellow = new Scalar(35, 255, 255);
    public enum Stage {
        CONTOURS_OVERLAYED_ON_FRAME,
        RED_MASK,
        BLUE_MASK,
        YELLOW_MASK,
        RAW_IMAGE
    }

    private BlueStateMachineAuto.Stage stageToRenderToViewport = BlueStateMachineAuto.Stage.CONTOURS_OVERLAYED_ON_FRAME;
    private final BlueStateMachineAuto.Stage[] stages = BlueStateMachineAuto.Stage.values();





    public static class Reading {
        public final boolean hasTag;
        public final int id;
        public final double xIn, yIn, zIn;      // inches
        public final double rangeIn;            // inches (straight-line)
        public final double bearingDeg, elevDeg;
        public final double smoothedDistanceIn; // inches, based on TagConfig.USE_RANGE/Y and SMOOTH_ALPHA

        public Reading(boolean hasTag, int id,
                       double xIn, double yIn, double zIn,
                       double rangeIn, double bearingDeg, double elevDeg,
                       double smoothedDistanceIn) {
            this.hasTag = hasTag;
            this.id = id;
            this.xIn = xIn;
            this.yIn = yIn;
            this.zIn = zIn;
            this.rangeIn = rangeIn;
            this.bearingDeg = bearingDeg;
            this.elevDeg = elevDeg;
            this.smoothedDistanceIn = smoothedDistanceIn;
        }


    }

    /** Build processor + portal. Call once in init. */
    public void start(HardwareMap hardwareMap) {
        // ensure clean restart if start() is called again
        stop();

        processor = new AprilTagProcessor.Builder()
                .setDrawAxes(VisionConfig.DRAW_AXES)
                .setDrawTagOutline(VisionConfig.DRAW_OUTLINE)
                .setDrawTagID(VisionConfig.DRAW_ID)
                .build();

        VisionPortal.Builder builder = new VisionPortal.Builder();

        if (VisionConfig.USE_WEBCAM) {
            builder.setCamera(hardwareMap.get(WebcamName.class, VisionConfig.WEBCAM_NAME));
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }

        builder.addProcessor(processor);
        portal = builder.build();
    }

    /** Stop and free camera resources (e.g., at OpMode end). */
    public void stop() {
        if (portal != null) {
            portal.close();
            portal = null;
        }
        processor = null;
        lastDistanceIn = Double.NaN;
    }

    public Reading getLatest() {
        if (processor == null) {
            return new Reading(false, -1, 0, 0, 0, 0, 0, 0, Double.NaN);
        }

        List<AprilTagDetection> dets = processor.getDetections();
        if (dets == null || dets.isEmpty()) {
            lastDistanceIn = smoothValue(Double.NaN, lastDistanceIn, VisionConfig.SMOOTH_ALPHA);
            return new Reading(false, -1, 0, 0, 0, 0, 0, 0, lastDistanceIn);
        }

        AprilTagDetection best = pickBest(dets);
        if (best == null || best.ftcPose == null) {
            lastDistanceIn = smoothValue(Double.NaN, lastDistanceIn, VisionConfig.SMOOTH_ALPHA);
            return new Reading(false, -1, 0, 0, 0, 0, 0, 0, lastDistanceIn);
        }

        int tagId = (best instanceof AprilTagSingleDetection) ? ((AprilTagSingleDetection) best).id : -1;

        double measuredDistanceIn = VisionConfig.USE_RANGE ? best.ftcPose.range : best.ftcPose.y;

        lastDistanceIn = smoothValue(measuredDistanceIn, lastDistanceIn, VisionConfig.SMOOTH_ALPHA);

        return new Reading(
                true,
                tagId,
                best.ftcPose.x,
                best.ftcPose.y,
                best.ftcPose.z,
                best.ftcPose.range,
                best.ftcPose.bearing,
                best.ftcPose.elevation,
                lastDistanceIn
        );
    }

    private AprilTagDetection pickBest(List<AprilTagDetection> dets) {
        AprilTagDetection preferred = null;
        AprilTagDetection closest = null;
        double bestRange = Double.POSITIVE_INFINITY;

        for (AprilTagDetection d : dets) {
            if (d == null || d.ftcPose == null) continue;

            int tagId = (d instanceof AprilTagSingleDetection) ? ((AprilTagSingleDetection) d).id : -1;

            if (VisionConfig.PREFERRED_ID > 0 && tagId == VisionConfig.PREFERRED_ID) {
                preferred = d;
            }
            if (d.ftcPose.range < bestRange) {
                bestRange = d.ftcPose.range;
                closest = d;
            }
        }
        return (preferred != null) ? preferred : closest;
    }

    private static double smoothValue(double newVal, double prev, double alpha) {
        // alpha in (0,1], where 1 means no smoothing
        if (Double.isNaN(newVal)) return prev;
        if (Double.isNaN(prev)) return newVal;
        alpha = clamp(alpha, 0.0, 1.0);
        return alpha * newVal + (1.0 - alpha) * prev;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
    private double findLargestContour(Mat mask, List<MatOfPoint> contourList) {
        for (MatOfPoint c : contourList) {
            c.release(); // Free native RAM before clearing
        }
        contourList.clear();

        Imgproc.findContours(mask, contourList, hierarchy, Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);

        double largestArea = 0;
        for (MatOfPoint contour : contourList) {
            double area = Imgproc.contourArea(contour);
            if (area > largestArea) {
                largestArea = area;
            }
        }
        return largestArea;
    }
    public Mat processFrame(Mat input) {
        // 1. Convert RGB input to HSV
        Imgproc.cvtColor(input, hsvMat, Imgproc.COLOR_RGB2HSV);

        // 2. Create separate masks for Pollen (Yellow), Red, and Blue
        Core.inRange(hsvMat, lowerYellow, upperYellow, yellowMask);
        Core.inRange(hsvMat, lowerRed, upperRed, redMask);
        Core.inRange(hsvMat, lowerBlue, upperBlue, blueMask);

        // 3. Find contours on each specific color mask
        maxPollenContourArea = findLargestContour(yellowMask, PollenContoursList);
        maxRedContourArea = findLargestContour(redMask, RedContoursList);
        maxBlueContourArea = findLargestContour(blueMask, BlueContoursList);

        numContoursFound = PollenContoursList.size() + RedContoursList.size() + BlueContoursList.size();

        // 4. Draw color-coded contours onto the preview frame
        input.copyTo(contoursOnFrameMat);
        Imgproc.drawContours(contoursOnFrameMat, PollenContoursList, -1, new Scalar(255, 255, 0), 3, 8); // Yellow
        Imgproc.drawContours(contoursOnFrameMat, RedContoursList, -1, new Scalar(255, 0, 0), 3, 8);      // Red
        Imgproc.drawContours(contoursOnFrameMat, BlueContoursList, -1, new Scalar(0, 0, 255), 3, 8);     // Blue

        switch (stageToRenderToViewport) {
            case YELLOW_MASK:
                return yellowMask;

            case RED_MASK:
                return redMask;

            case BLUE_MASK:
                return blueMask;

            case CONTOURS_OVERLAYED_ON_FRAME:
                return contoursOnFrameMat;

            case RAW_IMAGE:
            default:
                return input;
        }
    }
}