package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "Servo Test", group = "Concept")
@Config
public class ServoTest extends OpMode {

    private DcMotorEx swerve_motor;
    private Servo swerve;

    Gamepad currentGamepad1 = new Gamepad();
    Gamepad previousGamepad1 = new Gamepad();
    public static String[] servoList = {"brSteer", "blSteer", "frSteer", "flSteer"};
    public static String[] motorList = {"brDrive", "blDrive", "frDrive", "flDrive"};

    private int currentIndex = 0;

    public static double servoTarget = 0;
    public static double motorTarget = 0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        loadHardware();
    }

    private void loadHardware() {
        swerve_motor = hardwareMap.get(DcMotorEx.class, motorList[currentIndex]);
        swerve = hardwareMap.get(Servo.class, servoList[currentIndex]);
    }

    @Override
    public void loop() {

        previousGamepad1.copy(currentGamepad1);
        currentGamepad1.copy(gamepad1);

        if (currentGamepad1.right_bumper && !previousGamepad1.right_bumper) {
            currentIndex++;
            if (currentIndex >= servoList.length) currentIndex = 0;
            loadHardware();
        }

        if (currentGamepad1.left_bumper && !previousGamepad1.left_bumper) {
            currentIndex--;
            if (currentIndex < 0) currentIndex = servoList.length - 1;
            loadHardware();
        }

        if (currentGamepad1.dpad_up && !previousGamepad1.dpad_up) {
            servoTarget += 0.01;
        }

        if (currentGamepad1.dpad_down && !previousGamepad1.dpad_down) {
            servoTarget -= 0.01;
        }

        servoTarget = Math.max(0.0, Math.min(1.0, servoTarget));

        swerve.setPosition(servoTarget);
        swerve_motor.setPower(motorTarget);

        telemetry.addData("Selected Index", currentIndex);
        telemetry.addData("Servo", servoList[currentIndex]);
        telemetry.addData("Motor", motorList[currentIndex]);
        telemetry.addData("Servo Target", servoTarget);
        telemetry.addData("Motor Target", motorTarget);
        telemetry.addData("Motor Current", swerve_motor.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Motor RPM", swerve_motor.getVelocity() / 28 * 60);
        telemetry.update();
    }
}