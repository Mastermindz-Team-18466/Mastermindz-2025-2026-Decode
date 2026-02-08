package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.testing.Camera;
import org.opencv.core.Rect;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.opencv.imgproc.Imgproc;

@TeleOp(name = "Ball Detection Test", group = "Test")
public class BallDetectionTest extends OpMode {
    OpenCvCamera webcam1;
    Camera.DetectBallsPipeline pipeline1;
    boolean webcam1Ready = false;

    @Override
    public void init() {
        // Webcam 1 setup
        webcam1 = OpenCvCameraFactory.getInstance().createWebcam(
                hardwareMap.get(WebcamName.class, "Webcam 1"));
        pipeline1 = new Camera.DetectBallsPipeline("Webcam 1");
        webcam1.setPipeline(pipeline1);
        webcam1.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
            @Override
            public void onOpened() {
                webcam1.startStreaming(320, 240, OpenCvCameraRotation.UPSIDE_DOWN);
                webcam1Ready = true;
            }

            @Override
            public void onError(int errorCode) {
                telemetry.addData("Webcam 1 error", errorCode);
            }
        });

        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void loop() {
        telemetry.addData("Status", "Running");

        if (webcam1Ready) {
            Mat currentFrame1 = pipeline1.getLatestFrame();

            Camera.DetectBallsPipeline.ContourResult contours =
                    pipeline1.getContours(currentFrame1);

            boolean detected = pipeline1.detectSampleInFront(currentFrame1);
            telemetry.addData("Sample in front (Cam 1)", detected);

            telemetry.addData("Valid Contours Count", contours.validContours.size());
            telemetry.addData("Invalid Contours Count", contours.invalidContours.size());

            int validIndex = 0;
            for (MatOfPoint contour : contours.validContours) {
                Rect rect = Imgproc.boundingRect(contour);
                double area = Imgproc.contourArea(contour);

                int centerX = rect.x + rect.width / 2;
                int centerY = rect.y + rect.height / 2;

                telemetry.addData("Valid[" + validIndex + "]", String.format("Area=%.0f Center=(%d,%d)", area, centerX, centerY)
                );
                validIndex++;
            }

            int invalidIndex = 0;
            for (MatOfPoint contour : contours.invalidContours) {
                Rect rect = Imgproc.boundingRect(contour);
                double area = Imgproc.contourArea(contour);

                int centerX = rect.x + rect.width / 2;
                int centerY = rect.y + rect.height / 2;

                telemetry.addData("Invalid[" + invalidIndex + "]", String.format("Area=%.0f Center=(%d,%d)", area, centerX, centerY)
                );
                invalidIndex++;
            }

        } else {
            telemetry.addData("Webcam 1", "Not ready yet");
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        if (webcam1 != null) webcam1.stopStreaming();
    }
}