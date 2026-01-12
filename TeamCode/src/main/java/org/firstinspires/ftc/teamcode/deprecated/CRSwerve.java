package org.firstinspires.ftc.teamcode.deprecated;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.teamcode.subsystems.RTPAxon;

@TeleOp(name = "CR Swerve", group = "test")
@Config
@Disabled
public class CRSwerve extends OpMode {

    DcMotorEx flDrive, frDrive, blDrive, brDrive;
    CRServo flSteer, frSteer, blSteer, brSteer;
    AnalogInput flEncoder, frEncoder, blEncoder, brEncoder;
    RTPAxon flRTP, frRTP, blRTP, brRTP;

    final double STICK_DEAD = 0.08;
    final double MOTOR_MIN = 0.25;

    double flRot, frRot, blRot, brRot;

    @Override
    public void init() {

        flDrive = hardwareMap.get(DcMotorEx.class, "flDrive");
        frDrive = hardwareMap.get(DcMotorEx.class, "frDrive");
        blDrive = hardwareMap.get(DcMotorEx.class, "blDrive");
        brDrive = hardwareMap.get(DcMotorEx.class, "brDrive");

        brDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        frDrive.setDirection(DcMotorSimple.Direction.REVERSE);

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

        flRTP = new RTPAxon(flSteer, flEncoder, 0.12, 5);
        frRTP = new RTPAxon(frSteer, frEncoder, 0.12, 5);
        blRTP = new RTPAxon(blSteer, blEncoder, 0.12, 5);
        brRTP = new RTPAxon(brSteer, brEncoder, 0.12, 5);

        flRot = frRot = blRot = brRot = 0;

        telemetry.addLine("CR Swerve Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {

        double xInput = deadzone(-gamepad1.left_stick_y, STICK_DEAD);
        double yInput = deadzone(gamepad1.left_stick_x, STICK_DEAD);
        double rx = deadzone(gamepad1.right_stick_x, STICK_DEAD);

        double translMag = Math.hypot(xInput, yInput);
        double translAngleRad = Math.atan2(yInput, xInput);
        double translAngleDeg = Math.toDegrees(translAngleRad);

        double trigger = gamepad1.right_trigger;
        double basePower = trigger > 0 ? trigger * (1.0 - MOTOR_MIN) + MOTOR_MIN : 0.0;

        if (translMag > 0) {
            flRot = computeRotation(flRot, translAngleDeg);
            frRot = computeRotation(frRot, translAngleDeg);
            blRot = computeRotation(blRot, translAngleDeg);
            brRot = computeRotation(brRot, translAngleDeg);
        }

        flRTP.setTargetRotation(flRot);
        frRTP.setTargetRotation(frRot);
        blRTP.setTargetRotation(blRot);
        brRTP.setTargetRotation(brRot);

        flRTP.update();
        frRTP.update();
        blRTP.update();
        brRTP.update();

        double sinT = Math.sin(translAngleRad);
        double cosT = Math.cos(translAngleRad);
        double rotScale = rx * 2;

        double flPower = basePower + rotScale * (cosT + sinT);
        double frPower = basePower - rotScale * (cosT - sinT);
        double blPower = basePower + rotScale * (cosT - sinT);
        double brPower = basePower - rotScale * (cosT + sinT);

        if (Math.abs(shortestDelta(flRot, translAngleDeg)) > 90) flPower *= -1;
        if (Math.abs(shortestDelta(frRot, translAngleDeg)) > 90) frPower *= -1;
        if (Math.abs(shortestDelta(blRot, translAngleDeg)) > 90) blPower *= -1;
        if (Math.abs(shortestDelta(brRot, translAngleDeg)) > 90) brPower *= -1;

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

        /* ================= TELEMETRY ================= */

        telemetry.addData("Left Stick (x,y)", "%.2f , %.2f", xInput, yInput);
        telemetry.addData("Right Stick X", "%.2f", rx);
        telemetry.addData("Transl Angle (deg)", "%.1f", translAngleDeg);
        telemetry.addData("Base Power", "%.2f", basePower);

        telemetry.addLine("---- Module Target Rotations ----");
        telemetry.addData("FL Rot", "%.1f", flRot);
        telemetry.addData("FR Rot", "%.1f", frRot);
        telemetry.addData("BL Rot", "%.1f", blRot);
        telemetry.addData("BR Rot", "%.1f", brRot);

        telemetry.update();
    }

    double computeRotation(double current, double target) {
        double delta = (target - current + 180) % 360 - 180;
        if (Math.abs(delta) > 90) {
            current += delta + 180;
        } else {
            current += delta;
        }
        return current % 360;
    }

    double shortestDelta(double current, double target) {
        return (target - current + 180) % 360 - 180;
    }

    double deadzone(double v, double z) {
        if (Math.abs(v) < z) return 0.0;
        double sign = Math.signum(v);
        v = (Math.abs(v) - z) / (1.0 - z);
        return sign * v * v;
    }
}
