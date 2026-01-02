package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.teamcode.subsystems.RTPAxon;

@TeleOp(name = "CR Swerve", group = "test")
@Config
public class CRSwerve extends OpMode {

    DcMotorEx flDrive, frDrive, blDrive, brDrive;
    CRServo flSteer, frSteer, blSteer, brSteer;
    AnalogInput flEncoder, frEncoder, blEncoder, brEncoder;
    RTPAxon flRTP, frRTP, blRTP, brRTP;

    final double TRACK_WIDTH = 17.0;
    final double WHEEL_BASE = 17.0;
    final double R = Math.hypot(TRACK_WIDTH, WHEEL_BASE);
    final double STICK_DEAD = 0.08;
    final double MOTOR_MIN = 0.25;

    @Override
    public void init() {

        flDrive = hardwareMap.get(DcMotorEx.class, "flDrive");
        frDrive = hardwareMap.get(DcMotorEx.class, "frDrive");
        blDrive = hardwareMap.get(DcMotorEx.class, "blDrive");
        brDrive = hardwareMap.get(DcMotorEx.class, "brDrive");

        blDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        brDrive.setDirection(DcMotorSimple.Direction.REVERSE);

        DcMotorEx[] drives = {flDrive, frDrive, blDrive, brDrive};
        for (DcMotorEx d : drives) {
            d.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            d.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        }

        flSteer = hardwareMap.crservo.get("flSteer");
        frSteer = hardwareMap.crservo.get("frSteer");
        blSteer = hardwareMap.crservo.get("blSteer");
        brSteer = hardwareMap.crservo.get("brSteer");

        flEncoder = hardwareMap.get(AnalogInput.class, "FL");
        frEncoder = hardwareMap.get(AnalogInput.class, "FR");
        blEncoder = hardwareMap.get(AnalogInput.class, "BL");
        brEncoder = hardwareMap.get(AnalogInput.class, "BR");

        flRTP = new RTPAxon(flSteer, flEncoder);
        frRTP = new RTPAxon(frSteer, frEncoder);
        blRTP = new RTPAxon(blSteer, blEncoder);
        brRTP = new RTPAxon(brSteer, brEncoder);
    }

    @Override
    public void loop() {

        double xInput = deadzone(-gamepad1.left_stick_y, STICK_DEAD);
        double yInput = deadzone(gamepad1.left_stick_x, STICK_DEAD);
        double rx = deadzone(gamepad1.right_stick_x, STICK_DEAD);

        double translMag = Math.hypot(xInput, yInput);
        double translAngleRad = Math.atan2(yInput, xInput);

        double translAngleDeg = Math.toDegrees(translAngleRad);
        flRTP.setTargetRotation(translAngleDeg);
        frRTP.setTargetRotation(translAngleDeg);
        blRTP.setTargetRotation(translAngleDeg);
        brRTP.setTargetRotation(translAngleDeg);

        flRTP.update();
        frRTP.update();
        blRTP.update();
        brRTP.update();

        double trigger = gamepad1.right_trigger;
        double basePower = trigger > 0 ? trigger * (1.0 - MOTOR_MIN) + MOTOR_MIN : 0.0;

        double sinT = Math.sin(translAngleRad);
        double cosT = Math.cos(translAngleRad);
        double rotScale = rx * 0.5;

        double flPower = basePower + rotScale * ( cosT + sinT );
        double frPower = basePower - rotScale * ( cosT - sinT );
        double blPower = basePower + rotScale * ( cosT - sinT );
        double brPower = basePower - rotScale * ( cosT + sinT );

        double max = Math.max(Math.max(Math.abs(flPower), Math.abs(frPower)),
                Math.max(Math.abs(blPower), Math.abs(brPower)));
        if (max > 1.0) {
            flPower /= max;
            frPower /= max;
            blPower /= max;
            brPower /= max;
        }

        flDrive.setPower(flPower);
        frDrive.setPower(frPower);
        blDrive.setPower(blPower);
        brDrive.setPower(brPower);
    }

    double deadzone(double v, double z) {
        if (Math.abs(v) < z) return 0.0;
        double sign = Math.signum(v);
        v = (Math.abs(v) - z) / (1.0 - z);
        return sign * v * v;
    }
}
