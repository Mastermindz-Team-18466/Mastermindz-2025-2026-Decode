package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "Swerve", group = "Concept")
@Config
@Disabled
public class Swerve extends OpMode {
    private DcMotorEx swerve_motor;
    private Servo swerve;
    Gamepad currentGamepad1 = new Gamepad();
    Gamepad previousGamepad1 = new Gamepad();
    public static String servoName = "brSteer";
    public static String motorName = "brDrive";
    public static double servoTarget = 0;
    public static double motorTarget = 0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        swerve_motor = hardwareMap.get(DcMotorEx.class, motorName);
        swerve = hardwareMap.get(Servo.class, servoName);
    }

    @Override
    public void loop() {
        // Copy gamepad states
        previousGamepad1.copy(currentGamepad1);
        currentGamepad1.copy(gamepad1);

        // Rising-edge detection for dpad
        if (currentGamepad1.dpad_up && !previousGamepad1.dpad_up) {
            servoTarget += 0.05;
        }

        if (currentGamepad1.dpad_down && !previousGamepad1.dpad_down) {
            servoTarget -= 0.05;
        }

        // Clamp servo range
        servoTarget = Math.max(0.0, Math.min(1.0, servoTarget));

        // Apply outputs
        swerve.setPosition(servoTarget);
        swerve_motor.setPower(motorTarget);

        telemetry.addData("Servo Target", servoTarget);
        telemetry.update();
    }
}