package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Swerve Drivetrain")
@Config
public class SwerveDrivetrain extends OpMode {

    DcMotorEx flDrive, frDrive, blDrive, brDrive;
    Servo flSteer, frSteer, blSteer, brSteer;

    final double TRACK_WIDTH = 17.0;
    final double WHEEL_BASE = 17.0;
    final double R = Math.hypot(TRACK_WIDTH, WHEEL_BASE);

    final double FL_CENTER = 0.483;
    final double FR_CENTER = 0.502;
    final double BL_CENTER = 0.486;
    final double BR_CENTER = 0.510;

    final double DEG_TO_SERVO = 0.287 / 90.0;
    final double MOTOR_MIN = 0.25;
    final double STICK_DEAD = 0.08;
    final double SNAP_RAD = Math.toRadians(5);

    public static double kP = 1;
    public static double kI = 0.0;
    public static double kD = 0.000005;
    public static double kMovingP = 0.05;

    double[] steerTarget = new double[4];
    double[] steerIntegral = new double[4];
    double[] steerPrevErr = new double[4];
    double lastTime;
    boolean forward_mode = true;
    boolean backward_mode = true;
    boolean prevForward = true;
    boolean moving = false;
    boolean prevMoving = false;

    double millis = 0;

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

        blDrive.setDirection(DcMotorSimple.Direction.REVERSE);

        DcMotorEx[] drives = {flDrive, frDrive, blDrive, brDrive};
        for (int i = 0; i < 4; i++) {
            drives[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            drives[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        steerTarget[0] = FL_CENTER;
        steerTarget[1] = FR_CENTER;
        steerTarget[2] = BL_CENTER;
        steerTarget[3] = BR_CENTER;

        flSteer.setPosition(steerTarget[0]);
        frSteer.setPosition(steerTarget[1]);
        blSteer.setPosition(steerTarget[2]);
        brSteer.setPosition(steerTarget[3]);

        lastTime = getRuntime();
    }

    @Override
    public void loop() {
        double now = getRuntime();
        double dt = now - lastTime;
        lastTime = now;
        prevMoving = moving;
        prevForward = forward_mode;

        double xInput = deadzone(-gamepad1.left_stick_y, STICK_DEAD);
        double yInput = deadzone(gamepad1.left_stick_x, STICK_DEAD);
        double rx = deadzone(gamepad1.right_stick_x, STICK_DEAD);

        boolean driveEnabled = Math.abs(xInput) > 0.02 || Math.abs(yInput) > 0.02 || Math.abs(rx) > 0.02;

        double xSnap = xInput;
        double ySnap = yInput;

        if (Math.abs(xSnap) > 0.01 || Math.abs(ySnap) > 0.01) {
            double ang = Math.atan2(ySnap, xSnap);
            double mag = Math.hypot(xSnap, ySnap);

            if (Math.abs(ang) < SNAP_RAD) {
                xSnap = mag;
                ySnap = 0;
            } else if (Math.abs(ang - Math.PI / 2) < SNAP_RAD) {
                xSnap = 0;
                ySnap = mag;
            } else if (Math.abs(ang + Math.PI / 2) < SNAP_RAD) {
                xSnap = 0;
                ySnap = -mag;
            } else if (Math.abs(Math.abs(ang) - Math.PI) < SNAP_RAD) {
                xSnap = -mag;
                ySnap = 0;
            }
        }

        if (flDrive.getPower() == 0) {
            moving = false;
        } else {
            if (!prevMoving && xSnap >= 0) {
                forward_mode = false;
            } else if (!prevMoving && xSnap < 0) {
                forward_mode = true;
            }
        }

        double x = (driveEnabled && rx == 0) ? xSnap : 0.0;
        double y =  (driveEnabled && rx == 0) ? ySnap : 0.0;

        double a = x;
        double b = x;
        double c = y;
        double d = y;

        double e = xSnap;
        double f = xSnap;
        double g = ySnap;
        double h = ySnap;

        if (Math.abs(xSnap) < 0.02 && Math.abs(ySnap) < 0.02) {
            a -= rx * (WHEEL_BASE / R);
            b += rx * (WHEEL_BASE / R);
            c -= rx * (WHEEL_BASE / R);
            d += rx * (WHEEL_BASE / R);

            e -= rx * (WHEEL_BASE / R);
            f += rx * (WHEEL_BASE / R);
            g -= rx * (WHEEL_BASE / R);
            h += rx * (WHEEL_BASE / R);
        }

        double[] speeds = new double[4];
        double[] angles = new double[4];

        speeds[0] = Math.signum(Math.hypot(b, d));
        speeds[1] = Math.signum(Math.hypot(b, c));
        speeds[2] = Math.signum(Math.hypot(a, d));
        speeds[3] = Math.signum(Math.hypot(a, c));

        angles[0] = Math.atan2(h, f);
        angles[1] = Math.atan2(g, f);
        angles[2] = Math.atan2(h, e);
        angles[3] = Math.atan2(g, e);

        double max = speeds[0];
        for (int i = 1; i < 4; i++) if (speeds[i] > max) max = speeds[i];
        if (max > 1.0) for (int i = 0; i < 4; i++) speeds[i] /= max;

        Servo[] steers = {flSteer, frSteer, blSteer, brSteer};
        DcMotorEx[] drives = {flDrive, frDrive, blDrive, brDrive};

        if (Math.abs(xSnap) < 0.02 && Math.abs(ySnap) < 0.02) {
            speeds[1] = -speeds[1];
            speeds[2] = -speeds[2];
        }

        double translationalMag = Math.hypot(-gamepad1.left_stick_y, gamepad1.left_stick_x);
        double rotationalMag = Math.abs(rx);

        double commandMag = Math.max(translationalMag, rotationalMag);

        double scaledPower = commandMag * (1.0 - MOTOR_MIN);

        for (int i = 0; i < 4; i++) {
            double angle = angles[i];
            double speed = speeds[i];

            if (angle > Math.PI / 2) {
                angle -= Math.PI;
                speed = -speed;
            } else if (angle < -Math.PI / 2) {
                angle += Math.PI;
                speed = -speed;
            }

            steerTarget[i] = angleToPos(i, angle);

            double pos = steers[i].getPosition();
            double err = steerTarget[i] - pos;

            steerIntegral[i] += err * dt;
            double deriv = (err - steerPrevErr[i]) / dt;
            steerPrevErr[i] = err;

            if (Math.abs(rx) > 0.02 || Math.abs(xSnap) > 0.02 || Math.abs(ySnap) > 0.02) {
                double out = 0;

                if (Math.abs(brDrive.getPower()) > 0) {
                    out = pos + (kMovingP * err + kI * steerIntegral[i] + kD * deriv);
                } else {
                    out = pos + (kP * err + kI * steerIntegral[i] + kD * deriv);
                }

                if (out < 0) out = 0;
                if (out > 1) out = 1;

                steers[i].setPosition(out);
            }

            if (prevForward != forward_mode) {
                millis = System.currentTimeMillis();
            }

            if (!gamepad1.right_bumper && driveEnabled && System.currentTimeMillis() - millis > 500) {
                drives[i].setPower(speed * scaledPower + 0.25);
            }

            else { drives[i].setPower(0.0); }
        }

        telemetry.addData("Translational Mag: ", translationalMag);
        telemetry.addData("Y: ", gamepad1.left_stick_y);
        telemetry.addData("X: ", gamepad1.left_stick_x);
        telemetry.update();
    }

    double angleToPos(int module, double angleRad) {
        double deg = Math.toDegrees(angleRad);
        double delta = deg * DEG_TO_SERVO;
        if (module == 0) return FL_CENTER + delta;
        if (module == 1) return FR_CENTER + delta;
        if (module == 2) return BL_CENTER + delta;
        if (module == 3) return BR_CENTER + delta;
        return 0.5;
    }
    double deadzone(double v, double z) {
        if (Math.abs(v) < z) return 0.0;
        double sign = Math.signum(v);
        v = (Math.abs(v) - z) / (1.0 - z);
        return sign * v * v;
    }
}