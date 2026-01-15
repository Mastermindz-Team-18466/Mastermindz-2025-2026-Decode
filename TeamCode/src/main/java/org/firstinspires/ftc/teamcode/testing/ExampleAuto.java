package org.firstinspires.ftc.teamcode.testing;

import static java.lang.Math.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.PinpointWrapper;
import org.firstinspires.ftc.teamcode.SwerveDrivetrain;

@Autonomous(name = "Example Auto (Simple)")
public class ExampleAuto extends OpMode {

    /* ===== TUNABLES ===== */
    public static double kP_XY = 0.7;
    public static double MAX_POWER = 1;
    public static double POS_TOL_IN = 5;

    /* ===== HARDWARE ===== */
    private SwerveDrivetrain swerve;
    private PinpointWrapper odo;

    /* ===== STATE ===== */
    private Pose2D target = null;
    private boolean started = false;
    private double waitStartTime = 0;
    private enum State { FORWARD, WAIT, STRAFE, DONE }
    private State state = State.FORWARD;
    private double xCmd = 0;
    private double yCmd = 0;

    @Override
    public void init() {
        swerve = new SwerveDrivetrain(hardwareMap, gamepad1, gamepad2);

        odo = new PinpointWrapper(
                hardwareMap,
                new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0)
        );
    }

    @Override
    public void loop() {
        odo.updateInitDelay();
        odo.readPinpoint();

        Pose2D p = odo.getRobotPos();

        /* ---------- STATE MACHINE (VERY SIMPLE) ---------- */

        if (!started) {
            setForwardTarget(60);
            started = true;
        }

        switch (state) {
            case FORWARD:
                if (driveToTarget(false)) {
                    // Forward done → immediately strafe
                    setStrafeRightTarget(20);
                    state = State.STRAFE;
                }
                break;

            case STRAFE:
                if (driveToTarget(true)) {
                    state = State.DONE;
                }
                break;

            case DONE:
                swerve.drive(0, 0, 0);
                break;
        }

        swerve.telemMotorSpeeds(telemetry);
        telemetry.addData("xCmd", xCmd);
        telemetry.addData("yCmd", yCmd);
        telemetry.addData("State", state);
        telemetry.addData("X", p.getX(DistanceUnit.INCH));
        telemetry.addData("Y", p.getY(DistanceUnit.INCH));
        telemetry.addData("Heading", p.getHeading(AngleUnit.DEGREES));
        telemetry.update();
    }

    /* ================= CORE LOGIC ================= */

    private boolean driveToTarget(boolean strafe) {
        if (target == null) return true;

        Pose2D p = odo.getRobotPos();

        double errX = target.getX(DistanceUnit.INCH) - p.getX(DistanceUnit.INCH);
        double errY = target.getY(DistanceUnit.INCH) - p.getY(DistanceUnit.INCH);

        // FIELD → ROBOT
        double h = p.getHeading(AngleUnit.RADIANS);
        double rx =  errX * cos(h) + errY * sin(h);
        double ry = -errX * sin(h) + errY * cos(h);

        xCmd = clamp(rx * kP_XY, -MAX_POWER, MAX_POWER);
        yCmd = clamp(ry * kP_XY, -MAX_POWER, MAX_POWER);

        if (strafe) {
            xCmd = 0;
        }

        swerve.drive(xCmd, -yCmd, 0);

        if (hypot(rx, ry) < POS_TOL_IN) {
            swerve.drive(0, 0, 0);
            target = null;
            return true;
        }

        return false;
    }

    /* ================= TARGET HELPERS ================= */

    private void setForwardTarget(double inches) {
        Pose2D p = odo.getRobotPos();
        double h = p.getHeading(AngleUnit.RADIANS);

        target = new Pose2D(
                DistanceUnit.INCH,
                p.getX(DistanceUnit.INCH) + inches * cos(h),
                p.getY(DistanceUnit.INCH) + inches * sin(h),
                AngleUnit.RADIANS,
                h
        );
    }

    private void setStrafeRightTarget(double inches) {
        Pose2D p = odo.getRobotPos();
        double h = p.getHeading(AngleUnit.RADIANS);

        target = new Pose2D(
                DistanceUnit.INCH,
                p.getX(DistanceUnit.INCH) + inches * cos(h - PI / 2),
                p.getY(DistanceUnit.INCH) + inches * sin(h - PI / 2),
                AngleUnit.RADIANS,
                h
        );
    }

    private double now() {
        return System.currentTimeMillis() / 1000.0;
    }

    private double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}
