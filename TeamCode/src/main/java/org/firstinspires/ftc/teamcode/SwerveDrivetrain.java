package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Swerve TeleOp Simple X-Lock")
public class SwerveDrivetrain extends OpMode {

    DcMotorEx flDrive, frDrive, blDrive, brDrive;
    Servo flSteer, frSteer, blSteer, brSteer;

    final double TRACK_WIDTH = 17.0;
    final double WHEEL_BASE  = 17.0;
    final double R = Math.hypot(TRACK_WIDTH, WHEEL_BASE);
    final double SERVO_CENTER = 0.5;
    final double DEADZONE = 0.05;

    @Override
    public void init() {
        flDrive = hardwareMap.get(DcMotorEx.class, "flDrive");
        frDrive = hardwareMap.get(DcMotorEx.class, "frDrive");
        blDrive = hardwareMap.get(DcMotorEx.class, "blDrive");
        brDrive = hardwareMap.get(DcMotorEx.class, "brDrive");

        flSteer = hardwareMap.get(Servo.class, "flSteer");
        frSteer = hardwareMap.get(Servo.class, "frSteer");
        blSteer = hardwareMap.get(Servo.class, "blSteer");
        brSteer = hardwareMap.get(Servo.class, "brSteer");

        frDrive.setDirection(DcMotorEx.Direction.REVERSE);
        brDrive.setDirection(DcMotorEx.Direction.REVERSE);

        flSteer.setPosition(SERVO_CENTER);
        frSteer.setPosition(SERVO_CENTER);
        blSteer.setPosition(SERVO_CENTER);
        brSteer.setPosition(SERVO_CENTER);
    }

    @Override
    public void loop() {

        double y  = -gamepad1.left_stick_y;
        double x  =  gamepad1.left_stick_x;
        double rx =  gamepad1.right_stick_x;

        if (Math.abs(x) < DEADZONE) x = 0;
        if (Math.abs(y) < DEADZONE) y = 0;
        if (Math.abs(rx) < DEADZONE) rx = 0;

        boolean xLock = (x == 0 && y == 0 && rx == 0);

        double a = x - rx * (WHEEL_BASE / R);
        double b = x + rx * (WHEEL_BASE / R);
        double c = y - rx * (TRACK_WIDTH / R);
        double d = y + rx * (TRACK_WIDTH / R);

        double flSpeed = Math.hypot(b, d);
        double frSpeed = Math.hypot(b, c);
        double blSpeed = Math.hypot(a, d);
        double brSpeed = Math.hypot(a, c);

        if (!xLock) {
            double max = Math.max(
                    Math.max(flSpeed, frSpeed),
                    Math.max(blSpeed, brSpeed)
            );
            if (max > 1.0) {
                flSpeed /= max;
                frSpeed /= max;
                blSpeed /= max;
                brSpeed /= max;
            }
        }

        double flAngle = Math.atan2(d, b);
        double frAngle = Math.atan2(c, b);
        double blAngle = Math.atan2(d, a);
        double brAngle = Math.atan2(c, a);

        Servo[] steers = {flSteer, frSteer, blSteer, brSteer};
        DcMotorEx[] drives = {flDrive, frDrive, blDrive, brDrive};
        double[] speeds = {flSpeed, frSpeed, blSpeed, brSpeed};
        double[] targets = {flAngle, frAngle, blAngle, brAngle};

        if (!xLock) {
            for (int i = 0; i < 4; i++) {
                double current = servoToAngle(steers[i].getPosition());
                double delta = wrapAngle(targets[i] - current);
                if (Math.abs(delta) > Math.PI / 2) {
                    targets[i] = wrapAngle(targets[i] + Math.PI);
                    speeds[i] *= -1;
                }
                steers[i].setPosition(angleToServo(targets[i]));
                drives[i].setPower(speeds[i]);
            }
        } else {
            double[] xlockTargets = {Math.toRadians(45), Math.toRadians(-45), Math.toRadians(-45), Math.toRadians(45)};
            for (int i = 0; i < 4; i++) {
                steers[i].setPosition(angleToServo(xlockTargets[i]));
                drives[i].setPower(0);
            }
        }
    }

    double angleToServo(double angle) {
        return SERVO_CENTER + angle / (2 * Math.PI);
    }

    double servoToAngle(double servoPos) {
        return (servoPos - SERVO_CENTER) * (2 * Math.PI);
    }

    double wrapAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}