package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.Locale;

@Config
@TeleOp(name="goBILDA Pinpoint Example", group="Linear OpMode")
public class SensorGoBildaPinpointExample extends LinearOpMode {

    GoBildaPinpointDriver odo;
    private Servo turret_1;
    private Servo turret_2;

    double oldTime = 0;
    public static double tpos = 0.295;
    double lastHeading = 0;

    @Override
    public void runOpMode() {
        turret_1 = hardwareMap.get(Servo.class, "turretLeft");
        turret_2 = hardwareMap.get(Servo.class, "turretRight");
        turret_1.setPosition(tpos);
        turret_2.setPosition(tpos);

        odo = hardwareMap.get(GoBildaPinpointDriver.class,"odo");
        odo.setOffsets(-84.0, -168.0, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
        odo.resetPosAndIMU();

        lastHeading = odo.getPosition().getHeading(AngleUnit.DEGREES);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("X offset", odo.getXOffset(DistanceUnit.MM));
        telemetry.addData("Y offset", odo.getYOffset(DistanceUnit.MM));
        telemetry.addData("Device Version Number:", odo.getDeviceVersion());
        telemetry.addData("Heading Scalar", odo.getYawScalar());
        telemetry.update();

        waitForStart();
        resetRuntime();

        while (opModeIsActive()) {
            odo.update();

            double newTime = getRuntime();
            double loopTime = newTime - oldTime;
            double frequency = 1 / loopTime;
            oldTime = newTime;

            Pose2D pos = odo.getPosition();
            double currentHeading = pos.getHeading(AngleUnit.DEGREES);

            turret_1.setPosition(tpos);
            turret_2.setPosition(tpos);

            String poseData = String.format(Locale.US, "{H: %.3f}", currentHeading);
            telemetry.addData("Position", poseData);
            telemetry.addData("Turret Position", tpos);
            telemetry.update();
        }
    }
}
