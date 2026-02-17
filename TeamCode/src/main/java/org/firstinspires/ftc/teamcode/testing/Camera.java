package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvPipeline;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;

import java.util.ArrayList;
import java.util.List;
import org.opencv.core.*;

public class Camera extends OpMode {
    OpenCvCamera webcam1;
    @Override
    public void init() {
        webcam1 = OpenCvCameraFactory.getInstance().createWebcam(
                hardwareMap.get(WebcamName.class, "Webcam 1"));
        webcam1.setPipeline(new DetectBallsPipeline("Webcam 1"));
        webcam1.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
            @Override
            public void onOpened() {
                webcam1.startStreaming(320, 240, OpenCvCameraRotation.UPRIGHT);
            }

            @Override
            public void onError(int errorCode) {
                telemetry.addData("Webcam 1 Error", "Code: " + errorCode);
            }
        });
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void loop() {
        telemetry.addData("Status", "Running");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (webcam1 != null) webcam1.stopStreaming();
    }

    public static class DetectBallsPipeline extends OpenCvPipeline {
        private final Mat hsvMat = new Mat();
        private static final Scalar lowerGreen = new Scalar(35, 40, 40);
        private static final Scalar upperGreen = new Scalar(85, 255, 255);
        private static final Scalar lowerPurple = new Scalar(125, 40, 40);
        private static final Scalar upperPurple = new Scalar(160, 255, 255);
        private static final double MIN_CONTOUR_AREA = 1000;
        private final String cameraId;
        private Mat latestFrame = new Mat();

        public DetectBallsPipeline(String cameraId) {
            this.cameraId = cameraId;
        }
        public static class ContourResult {
            public final List<MatOfPoint> validContours;
            public final List<MatOfPoint> invalidContours;

            public ContourResult(List<MatOfPoint> validContours,
                                 List<MatOfPoint> invalidContours) {
                this.validContours = validContours;
                this.invalidContours = invalidContours;
            }
        }
        @Override
        public Mat processFrame(Mat input) {
            input.copyTo(latestFrame);
            return input;
        }

        public ContourResult getContours(Mat input) {

            Imgproc.cvtColor(input, hsvMat, Imgproc.COLOR_RGB2HSV);

            Mat greenMask = new Mat();
            Core.inRange(hsvMat, lowerGreen, upperGreen, greenMask);

            Mat purpleMask = new Mat();
            Core.inRange(hsvMat, lowerPurple, upperPurple, purpleMask);

            Mat combinedMask = new Mat();
            Core.bitwise_or(greenMask, purpleMask, combinedMask);

            // Optional morphology (highly recommended)
            Mat kernel = Imgproc.getStructuringElement(
                    Imgproc.MORPH_RECT,
                    new Size(7, 7)
            );
            Imgproc.morphologyEx(combinedMask, combinedMask, Imgproc.MORPH_OPEN, kernel);
            Imgproc.morphologyEx(combinedMask, combinedMask, Imgproc.MORPH_CLOSE, kernel);

            List<MatOfPoint> allContours = new ArrayList<>();
            Imgproc.findContours(
                    combinedMask,
                    allContours,
                    new Mat(),
                    Imgproc.RETR_EXTERNAL,
                    Imgproc.CHAIN_APPROX_SIMPLE
            );

            List<MatOfPoint> validContours = new ArrayList<>();
            List<MatOfPoint> invalidContours = new ArrayList<>();

            for (MatOfPoint contour : allContours) {
                if (Imgproc.contourArea(contour) >= MIN_CONTOUR_AREA) {
                    validContours.add(contour);
                } else {
                    invalidContours.add(contour);
                }
            }

            greenMask.release();
            purpleMask.release();
            combinedMask.release();
            kernel.release();

            return new ContourResult(validContours, invalidContours);
        }

        public boolean detectSampleInFront(Mat input) {

            ContourResult result = getContours(input);
            List<MatOfPoint> validContours = result.validContours;

            int centerX = input.cols() / 2;
            final double MIN_SCALE_AREA = 120000;
            final double MAX_SCALE_AREA = 750000;
            final int MIN_TOLERANCE = 50;
            final int MAX_TOLERANCE = 400;

            // Find largest area among valid contours
            double maxContourArea = 0;
            for (MatOfPoint contour : validContours) {
                double area = Imgproc.contourArea(contour);
                if (area > maxContourArea) {
                    maxContourArea = area;
                }
            }

            if (maxContourArea == 0) return false;

            // Scale and clamp tolerance
            double clampedArea = Math.max(MIN_SCALE_AREA, Math.min(MAX_SCALE_AREA, maxContourArea));
            int tolerance = (int) (MIN_TOLERANCE +
                    (clampedArea - MIN_SCALE_AREA) * (MAX_TOLERANCE - MIN_TOLERANCE) / (MAX_SCALE_AREA - MIN_SCALE_AREA));

            int bandLeft = centerX - tolerance;
            int bandRight = centerX + tolerance;
            int bandWidth = bandRight - bandLeft;

            // Check bounding box overlap
            for (MatOfPoint contour : validContours) {
                Rect boundingBox = Imgproc.boundingRect(contour);
                int left = boundingBox.x;
                int right = boundingBox.x + boundingBox.width;

                int overlapLeft = Math.max(left, bandLeft);
                int overlapRight = Math.min(right, bandRight);
                int overlapWidth = Math.max(0, overlapRight - overlapLeft);

                if (overlapWidth >= 0.7 * bandWidth) {
                    return true;
                }
            }
            return false;
        }

        public Mat getLatestFrame() {
            return latestFrame;
        }
    }
}