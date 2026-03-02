package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
public class SwerveDrivetrain {

    /* ======================== CONSTANTS ======================== */

    // Geometry
    private static final double TRACK_WIDTH = 13.904;
    private static final double WHEEL_BASE  = 11.527;
    private static final double R = Math.hypot(TRACK_WIDTH, WHEEL_BASE);

    // Servo calibration
    private static final double[] SERVO_CENTER = {
            0.49, // FL
            0.55, // FR
            0.51, // BL
            0.45  // BR
    };
    private static final double DEG_TO_SERVO = 0.287 / 90.0;

    // Input behavior
    public static final double STICK_DEAD = 0.1;
    private static final double SNAP_RAD   = Math.toRadians(5);
    private static final double DRIVE_EPS  = 0.02;

    // Drive behavior
    private static final double MOTOR_MIN = 0.2;
    private static final long   STEER_DELAY_MS = 500 * 3/4;
    private static final double MAX_SERVO_JUMP = 0.3;
    public static double ROT_LOCK_ANGLE = 0.698;

    // PID (Dashboard tunable)
    public static double kP = 1;
    public static double kI = 0.0;
    public static double kD = 0.000005;
    public static double kMovingP = 1;

    /* ======================== HARDWARE ======================== */

    private final DcMotorEx[] drives = new DcMotorEx[4];
    private final Servo[] steers     = new Servo[4];
    private final VoltageSensor voltageSensor;
    private static final double MAX_VOLTAGE = 13.0;

    /* ======================== STATE ======================== */

    private final double[] steerTarget   = new double[4];
    private final double[] steerIntegral = new double[4];
    private final double[] steerPrevErr  = new double[4];

    private double lastTime;
    private boolean delaying = false;
    private long delayStartMs = 0;

    // Track previous movement for moving → turning-only delay
    private boolean wheelsInTurn = false;
    private boolean wheelsInMv = true;

    /* ======================== INPUTS ======================== */

    private final Gamepad gamepad1;
    private final Gamepad gamepad2;

    /* ======================== CONSTRUCTOR ======================== */

    public SwerveDrivetrain(HardwareMap hardwareMap, Gamepad gamepad1, Gamepad gamepad2) {

        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;

        drives[0] = hardwareMap.get(DcMotorEx.class, "flDrive");
        drives[1] = hardwareMap.get(DcMotorEx.class, "frDrive");
        drives[2] = hardwareMap.get(DcMotorEx.class, "blDrive");
        drives[3] = hardwareMap.get(DcMotorEx.class, "brDrive");

        steers[0] = hardwareMap.get(Servo.class, "flSteer");
        steers[1] = hardwareMap.get(Servo.class, "frSteer");
        steers[2] = hardwareMap.get(Servo.class, "blSteer");
        steers[3] = hardwareMap.get(Servo.class, "brSteer");
        
        drives[2].setDirection(DcMotorSimple.Direction.REVERSE);
        drives[0].setDirection(DcMotorSimple.Direction.REVERSE);
        drives[1].setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotorEx drive : drives) {
            drive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        for (int i = 0; i < 4; i++) {
            steerTarget[i] = SERVO_CENTER[i];
            steers[i].setPosition(steerTarget[i]);
        }

        lastTime = System.currentTimeMillis() / 1000.0;

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
    }

    /* ======================== DRIVE LOOP ======================== */

    public void drive(double xIn, double yIn, double rx, boolean stop, double trig) {

        double now = System.currentTimeMillis() / 1000.0;
        double dt = now - lastTime;
        lastTime = now;

        double speedMult = 1;
        if (trig > 0.5) {
            speedMult = 0.5;
        }

        boolean driveEnabled =
                Math.abs(xIn) > DRIVE_EPS ||
                        Math.abs(yIn) > DRIVE_EPS ||
                        Math.abs(rx)  > DRIVE_EPS;

        // ---------- Snap translation ----------
        double[] snapped = snapTranslation(xIn, yIn);
        double xSnap = snapped[0];
        double ySnap = snapped[1];

        boolean translating = Math.hypot(xSnap, ySnap) > DRIVE_EPS;
        boolean rotating    = Math.abs(rx) > DRIVE_EPS;

        // ---------- Trigger delay on moving → turning-only ----------
        if (wheelsInMv && rotating && !translating) {
            delaying = true;
            delayStartMs = System.currentTimeMillis();
        }

        if (wheelsInTurn && translating) {
            delaying = true;
            delayStartMs = System.currentTimeMillis();
        }

        double[] rot_speeds = new double[4];
        double[] rot_angles = new double[4];
        double[] mv_speeds = new double[4];
        double[] mv_angles = new double[4];
        double[] speeds = new double[4];
        double[] angles = new double[4];

        if (rotating) {
            rot_angles[0] = ROT_LOCK_ANGLE;  // FL
            rot_angles[1] = -ROT_LOCK_ANGLE;  // FR
            rot_angles[2] = -ROT_LOCK_ANGLE;  // BL
            rot_angles[3] = ROT_LOCK_ANGLE;  // BR

            rot_speeds[0] = Math.signum(rx);
            rot_speeds[1] = -Math.signum(rx);
            rot_speeds[2] = Math.signum(rx);
            rot_speeds[3] = -Math.signum(rx);

        }

        if (translating) {
            double x = (driveEnabled) ? xSnap : 0.0;
            double y = (driveEnabled) ? ySnap : 0.0;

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

            mv_speeds[0] = Math.signum(Math.hypot(b, d));
            mv_speeds[1] = Math.signum(Math.hypot(b, c));
            mv_speeds[2] = Math.signum(Math.hypot(a, d));
            mv_speeds[3] = Math.signum(Math.hypot(a, c));

            mv_angles[0] = Math.atan2(h, f);
            mv_angles[1] = Math.atan2(g, f);
            mv_angles[2] = Math.atan2(h, e);
            mv_angles[3] = Math.atan2(g, e);

            if (Math.abs(xSnap) < DRIVE_EPS && Math.abs(ySnap) < DRIVE_EPS) {
                mv_speeds[1] *= -1;
                mv_speeds[2] *= -1;
            }
        }

        for (int i = 0; i < mv_angles.length; i++) {
            double transx = mv_speeds[i] * Math.cos(mv_angles[i]);
            double transy = mv_speeds[i] * Math.sin(mv_angles[i]);

            double rotx = rot_speeds[i] * Math.cos(rot_angles[i]);
            double roty = rot_speeds[i] * Math.sin(rot_angles[i]);

            double totalx = transx + rotx;
            double totaly = transy + roty;

            double speed = Math.hypot(totalx, totaly);
            double angle = Math.atan2(totaly, totalx);

            speeds[i] = speed * speedMult;
            angles[i] = angle;
        }

        // ---------- Drive scaling ----------
        double translationalMag = Math.hypot(xIn, yIn);
        double rotationalMag = Math.abs(rx);

        double commandMag = translating ? translationalMag : rotationalMag;

        double scaledPower = commandMag * (1.0 - MOTOR_MIN);

        // ---------- Module loop ----------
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

            boolean moving = Math.abs(rx) > DRIVE_EPS ||
                    Math.abs(xSnap) > DRIVE_EPS ||
                    Math.abs(ySnap) > DRIVE_EPS;

            if (moving) {
                updateSteerPID(i, dt);

                if (translating) {
                    wheelsInMv = true;
                    wheelsInTurn = false;
                } else if (rotating) {
                    wheelsInTurn = true;
                    wheelsInMv = false;
                }
            }

            if (Math.abs(steers[i].getPosition() - steerTarget[i]) > MAX_SERVO_JUMP && !delaying) {
                delayStartMs = System.currentTimeMillis();
                delaying = true;
            }

            if (!(gamepad1.right_trigger > 0.5) &&
                    driveEnabled &&
                    System.currentTimeMillis() - delayStartMs > STEER_DELAY_MS && !stop) {

                double rawPower =
                        speed * scaledPower + (speed >= 0 ? 1 : -1) * MOTOR_MIN;

                double batteryVoltage = voltageSensor.getVoltage();
                double requestedVolts = rawPower * batteryVoltage;

                requestedVolts = Math.max(-MAX_VOLTAGE, Math.min(MAX_VOLTAGE, requestedVolts));

                double finalPower = requestedVolts / batteryVoltage;

                drives[i].setPower(clamp(finalPower, -1, 1));
                delaying = false;
            } else {
                drives[i].setPower(0);
            }
        }
    }

    /* ======================== HELPERS ======================== */

    private void updateSteerPID(int i, double dt) {

        double pos = steers[i].getPosition();
        double err = steerTarget[i] - pos;

        steerIntegral[i] += err * dt;
        double deriv = (err - steerPrevErr[i]) / dt;
        steerPrevErr[i] = err;

        double k = Math.abs(drives[3].getPower()) > 0 ? kMovingP : kP;
        double out = pos + (k * err + kI * steerIntegral[i] + kD * deriv);

        steers[i].setPosition(clamp(out, 0, 1));
    }

    private double[] snapTranslation(double x, double y) {

        if (Math.abs(x) < 0.01 && Math.abs(y) < 0.01)
            return new double[]{x, y};

        double ang = Math.atan2(y, x);
        double mag = Math.hypot(x, y);

        if (Math.abs(ang) < SNAP_RAD) return new double[]{ mag, 0 };
        if (Math.abs(ang - Math.PI / 2) < SNAP_RAD) return new double[]{ 0, mag };
        if (Math.abs(ang + Math.PI / 2) < SNAP_RAD) return new double[]{ 0, -mag };
        if (Math.abs(Math.abs(ang) - Math.PI) < SNAP_RAD) return new double[]{ -mag, 0 };

        return new double[]{x, y};
    }

    private double angleToPos(int module, double angleRad) {
        return SERVO_CENTER[module] + Math.toDegrees(angleRad) * DEG_TO_SERVO;
    }

    public double deadzone(double v, double z) {
        if (Math.abs(v) < z) return 0;
        double s = Math.signum(v);
        v = (Math.abs(v) - z) / (1.0 - z);
        return s * v * v;
    }

    private double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }

    public void telemMotorSpeeds(Telemetry telemetry) {
        for (int i = 0; i < drives.length; i++) {
            telemetry.addData("Drive " + i, "%.2f", drives[i].getPower());
        }
    }
}
