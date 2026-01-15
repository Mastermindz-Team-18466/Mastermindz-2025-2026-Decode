package org.firstinspires.ftc.teamcode.deprecated;

import static java.lang.Math.*;

import java.util.ArrayDeque;
import java.util.Queue;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.PinpointWrapper;
import org.firstinspires.ftc.teamcode.SwerveDrivetrain;

public class SwerveAutoPather {

    /* ======================= TUNABLES ======================= */

    public static double kP_XY = 0.06;                 // inches → power
    public static double kP_HEADING = 0.015;           // rad → power

    public static double MAX_TRANSLATION = 0.8;
    public static double MAX_ROTATION = 0.6;

    public static double POS_TOL_IN = 0.75;
    public static double HEADING_TOL_RAD = toRadians(2);

    // HARD EXCLUSION THRESHOLDS
    public static double ROT_ONLY_THRESHOLD_RAD = toRadians(6);
    public static double ROT_STOP_THRESHOLD_RAD = toRadians(2);

    /* ======================= INTERNAL ======================= */

    private final SwerveDrivetrain swerve;
    private final PinpointWrapper odo;

    private final Queue<AutoStep> queue = new ArrayDeque<>();
    private AutoStep current = null;

    private double waitStartTime = 0;

    /* ======================= CONSTRUCTOR ======================= */

    public SwerveAutoPather(SwerveDrivetrain swerve, PinpointWrapper odo) {
        this.swerve = swerve;
        this.odo = odo;
    }

    /* ======================= STEP MODEL ======================= */

    private enum StepType {
        MOVE,
        WAIT
    }

    private static class AutoStep {
        StepType type;

        // MOVE
        double x;
        double y;
        double headingRad;

        // WAIT
        double waitSeconds;
    }

    /* ======================= PUBLIC API ======================= */

    public void clear() {
        queue.clear();
        current = null;
    }

    public boolean isFinished() {
        return current == null && queue.isEmpty();
    }

    /* ======================= QUEUE COMMANDS ======================= */

    public void forward(double inches) {
        Pose p = getPose();
        addMove(
                p.x + inches * cos(p.h),
                p.y + inches * sin(p.h),
                p.h
        );
    }

    public void backward(double inches) {
        forward(-inches);
    }

    public void strafeLeft(double inches) {
        Pose p = getPose();
        addMove(
                p.x + inches * cos(p.h + PI / 2),
                p.y + inches * sin(p.h + PI / 2),
                p.h
        );
    }

    public void strafeRight(double inches) {
        strafeLeft(-inches);
    }

    public void turnTo(double headingDeg) {
        Pose p = getPose();
        addMove(p.x, p.y, toRadians(headingDeg));
    }

    public void driveRelative(double inches, double angleDeg) {
        Pose p = getPose();
        double a = toRadians(angleDeg);
        addMove(
                p.x + inches * cos(p.h + a),
                p.y + inches * sin(p.h + a),
                p.h
        );
    }

    public void moveTo(double xIn, double yIn, double headingDeg) {
        addMove(xIn, yIn, toRadians(headingDeg));
    }

    public void waitSeconds(double seconds) {
        AutoStep s = new AutoStep();
        s.type = StepType.WAIT;
        s.waitSeconds = seconds;
        queue.add(s);
    }

    /* ======================= MAIN UPDATE ======================= */

    public void update() {

        // Load next step if needed
        if (current == null && !queue.isEmpty()) {
            current = queue.poll();
            if (current.type == StepType.WAIT) {
                waitStartTime = now();
            }
        }

        if (current == null) {
            swerve.drive(0, 0, 0);
            return;
        }

        /* ---------- WAIT ---------- */
        if (current.type == StepType.WAIT) {
            swerve.drive(0, 0, 0);
            if (now() - waitStartTime >= current.waitSeconds) {
                current = null;
            }
            return;
        }

        /* ---------- MOVE ---------- */
        Pose p = getPose();

        double errX = current.x - p.x;
        double errY = current.y - p.y;
        double errH = wrap(current.headingRad - p.h);

        // Done condition
        if (hypot(errX, errY) < POS_TOL_IN &&
                abs(errH) < HEADING_TOL_RAD) {

            swerve.drive(0, 0, 0);
            current = null;
            return;
        }

        /* ---------- ROTATION-FIRST LOGIC ---------- */

        boolean rotateOnly = abs(errH) > ROT_ONLY_THRESHOLD_RAD;
        boolean translateOnly = abs(errH) < ROT_STOP_THRESHOLD_RAD;

        // ROTATE ONLY
        if (rotateOnly) {
            double rCmd = clamp(errH * kP_HEADING,
                    -MAX_ROTATION,
                    MAX_ROTATION);

            // HARD LOCK: no translation allowed
            swerve.drive(0, 0, rCmd);
            return;
        }

        // TRANSLATE ONLY
        if (translateOnly) {

            // Field → robot transform
            double rx =  errX * cos(p.h) + errY * sin(p.h);
            double ry = -errX * sin(p.h) + errY * cos(p.h);

            double xCmd = clamp(rx * kP_XY,
                    -MAX_TRANSLATION,
                    MAX_TRANSLATION);

            double yCmd = clamp(ry * kP_XY,
                    -MAX_TRANSLATION,
                    MAX_TRANSLATION);

            // HARD LOCK: no rotation allowed
            swerve.drive(xCmd, yCmd, 0);
            return;
        }

        // Deadband zone between rotate/translate → stop
        swerve.drive(0, 0, 0);
    }

    /* ======================= INTERNAL HELPERS ======================= */

    private void addMove(double x, double y, double headingRad) {
        AutoStep s = new AutoStep();
        s.type = StepType.MOVE;
        s.x = x;
        s.y = y;
        s.headingRad = headingRad;
        queue.add(s);
    }

    private Pose getPose() {
        Pose2D p = odo.getRobotPos();
        return new Pose(
                p.getX(DistanceUnit.INCH),
                p.getY(DistanceUnit.INCH),
                p.getHeading(AngleUnit.RADIANS)
        );
    }

    private static class Pose {
        double x, y, h;
        Pose(double x, double y, double h) {
            this.x = x;
            this.y = y;
            this.h = h;
        }
    }

    private double now() {
        return System.currentTimeMillis() / 1000.0;
    }

    private double wrap(double a) {
        while (a > PI) a -= 2 * PI;
        while (a < -PI) a += 2 * PI;
        return a;
    }

    private double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}