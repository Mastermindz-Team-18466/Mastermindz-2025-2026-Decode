package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.subsystems.GamepadPair;
import org.firstinspires.ftc.teamcode.subsystems.RTPAxon;

@TeleOp(name = "Cont. Rotation Axon Test", group = "test")
@Config
@Disabled
public class CRTest extends OpMode {
    CRServo crservo;
    public static String crName = "blSteer";
    AnalogInput encoder;
    public static String encoderName = "BL";
    GamepadPair gamepads;
    RTPAxon servo;
    public static double p = 0.015;
    public static double i = 0;
    public static double d = 0;
    public static double angle = 0;
    public static double kFF = 0.12;
    public static double val = 5;
    public static double kalmanR = 1;
    public static double kalmanQ = 0.01;
    public static double maxPower = 0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        crservo = hardwareMap.crservo.get(crName);
        encoder = hardwareMap.get(AnalogInput.class, encoderName);
        gamepads = new GamepadPair(gamepad1, gamepad2);
        servo = new RTPAxon(crservo, encoder, kFF, val);
    }
    @Override
    public void loop() {
        servo.setKP(p);
        servo.setKI(i);
        servo.setKD(d);
        servo.setKalman(kalmanQ, kalmanR);
        servo.setMaxPower(maxPower);

        servo.update();

        servo.setTargetRotation(angle);

        telemetry.addData("Starting angle", servo.STARTPOS);
        telemetry.addLine(servo.log());
        telemetry.addData("NTRY", servo.ntry);
        telemetry.addData("target", servo.getTargetRotation());
        telemetry.addData("current", servo.getTotalRotation());
        telemetry.update();
    }
}