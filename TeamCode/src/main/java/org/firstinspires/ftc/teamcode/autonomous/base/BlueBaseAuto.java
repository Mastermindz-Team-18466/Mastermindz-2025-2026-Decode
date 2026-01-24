package org.firstinspires.ftc.teamcode.autonomous.base;

import static org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES;
import static java.lang.Math.*;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.PinpointWrapper;
import org.firstinspires.ftc.teamcode.subsystems.SwerveDrivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.autonomous.builder.Path;

@Config
public class BlueBaseAuto extends OpMode {

    /* ===== TUNABLES ===== */
    public static double kP_XY = 0.04;
    public static double kP_heading = 0.008;
    public static double MAX_POWER = 1;
    public static double POS_TOL_IN = 7;

    /* ===== HARDWARE ===== */
    private SwerveDrivetrain swerve;
    protected PinpointWrapper odo;
    private Intake intake;
    private TurretController turret;
    private Limelight3A limelight;
    private Flywheel flywheel;
    private Transfer transfer;
    protected Hood hood;

    /* ===== STEP MACHINE ===== */
    private int step = 1;
    public boolean started = false;
    public double waitStartTime = 0;

    /* ===== TARGETS ===== */
    private double xTarget = 0;
    private double yTarget = 0;
    private double startX = 0;
    private double startY = 0;

    protected double turretOffset = 0;

    private final ElapsedTime stopTimer = new ElapsedTime();
    private boolean stopPhase = true;

    /* ===== DRIVE COMMANDS ===== */
    private double xCmd = 0;
    private double yCmd = 0;
    private double rxCmd = 0;

    boolean autoShoot = false;
    boolean flywheelRequested = false;
    private boolean turretAutoEnabled = false;
    private boolean initialized = false;

    public static double flywheelS = 0.4;
    public static double flywheelV = 0.006;
    public static double flywheelTPS = 1000;
    public static double turretKp = 0.0003;
    boolean initTargetSet = false;
    public static Pose2D savedPose;

    public Path path;
    boolean shotOnce = false;

    @Override
    public void init() {
        swerve = new SwerveDrivetrain(hardwareMap, gamepad1, gamepad2);

        intake = new Intake(hardwareMap);

        turret = new TurretController(0.445, turretKp, 0.5, hardwareMap);
        turret.setPosition(0.445);

        limelight = hardwareMap.get(Limelight3A.class, "Lemonlight");
        limelight.pipelineSwitch(0);

        flywheel = new Flywheel(hardwareMap, flywheelS, flywheelV, 0.03, 0);
        flywheel.reset();

        transfer = new Transfer(hardwareMap);
        hood = new Hood(hardwareMap);
    }
    @Override
    public void init_loop() {
        if (!initTargetSet) {
            setRobotCentricTargetInit(-57, -25);
            initTargetSet = true;
        }
        driveToTargetInit();
    }

    @Override
    public void start() {
        limelight.start();
    }

    @Override
    public void loop() {
        odo.updateInitDelay();

        if (!initialized) {
            hood.setPosition(0);
            initialized = true;
        }

        odo.readPinpoint();

        flywheel.updateCoefficients(flywheelS, flywheelV, 0.03, 0);

        Pose2D p = odo.getRobotPos();
        double robotX = p.getX(DistanceUnit.INCH);
        double robotY = p.getY(DistanceUnit.INCH);
        double robotHeading = p.getHeading(DEGREES);

        double distance = pow(robotX, 2) + pow(112 - robotY, 2) + pow(45, 2);

        flywheelTPS =
                (7.27048e-8) * pow(distance, 2) +
                        0.0259069 * distance +
                        962.92974;

        flywheelTPS = min(1600, max(900, flywheelTPS));

        flywheel.setTargetVelocity(
                flywheel.isPreSpooling ? 1000 : flywheelTPS
        );

        double power = flywheel.update(
                flywheel.getTargetVelocity(),
                flywheel.getVelocity()
        );

        LLResult ll = limelight.getLatestResult();
        telemetry.addData("Limelight valid", ll != null && ll.isValid());
        if (ll != null) telemetry.addData("Limelight tx", ll.getTx());

        if (flywheelRequested) {
            flywheel.setPower(power);

            if ((autoShoot && flywheel.isReadyToShoot()) || (autoShoot && shotOnce)) {
                transfer.start();
                shotOnce = true;
            } else {
                transfer.stop();
            }
        } else {
            flywheel.stop();
            transfer.stop();
            turretAutoEnabled = false;
        }

        LLResult llresult = limelight.getLatestResult();

        double turretTargetAngle = turret.calculateTargetAngleBlue(robotX, robotY, robotHeading);

        boolean hasVisionTarget = llresult != null && llresult.isValid();

        if (turretAutoEnabled) {
            if (hasVisionTarget) {
                turret.updateFromTx(llresult.getTx() - turretOffset);
                telemetry.addData("LL Target X Offset:", llresult.getTx());
                telemetry.addData("LL Target Y Offset:", llresult.getTy());
            } else {
                turret.holdPosition();
            }
        } else {
            turret.setPosition(turret.positionFromAngle(turretTargetAngle));
        }

        swerve.telemMotorSpeeds(telemetry);
        telemetry.addData("Path index", path.getIndex());
        telemetry.addData("xCmd", xCmd);
        telemetry.addData("yCmd", yCmd);
        telemetry.addData("heading", robotHeading);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (odo != null) {
            savedPose = odo.getRobotPos();
        }
    }

    public void setRobotCentricTarget(double xInches, double yInches) {
        Pose2D p = odo.getRobotPos();
        startX = p.getX(DistanceUnit.INCH);
        startY = p.getY(DistanceUnit.INCH);
        xTarget = xInches;
        yTarget = yInches;
    }

    public boolean driveToTarget(boolean stop, boolean slowDown) {
        Pose2D p = odo.getRobotPos();

        double xErr = xTarget - (p.getX(DistanceUnit.INCH) - startX);
        double yErr = yTarget - (p.getY(DistanceUnit.INCH) - startY);

        if (slowDown) {
            xCmd = clamp(xErr * kP_XY * .2, -MAX_POWER, MAX_POWER);
            yCmd = clamp(yErr * kP_XY * .2, -MAX_POWER, MAX_POWER);
        } else {
            xCmd = clamp(xErr * kP_XY, -MAX_POWER, MAX_POWER);
            yCmd = clamp(yErr * kP_XY, -MAX_POWER, MAX_POWER);
        }

        swerve.drive(yCmd, xCmd, 0, stop);

        if (abs(xErr) < POS_TOL_IN && abs(yErr) < POS_TOL_IN) {
            swerve.drive(0, 0, 0, stop);
            return true;
        }
        return false;
    }

    public boolean turnToStraight() {
        Pose2D p = odo.getRobotPos();

        double headingErr = (p.getHeading(DEGREES) - 90);

        rxCmd = clamp(headingErr * kP_heading, -MAX_POWER, MAX_POWER);

        swerve.drive(0, 0, rxCmd, false);

        if (abs(headingErr) < 5) {
            swerve.drive(0, 0, 0, false);
            return true;
        }
        return false;
    }

    protected void setRobotCentricTargetInit(double xInches, double yInches) {
        Pose2D p = new Pose2D(DistanceUnit.INCH, 0, 112 - 20, DEGREES, 90);
        startX = p.getX(DistanceUnit.INCH);
        startY = p.getY(DistanceUnit.INCH);
        xTarget = xInches;
        yTarget = yInches;
    }



    protected void driveToTargetInit() {
        Pose2D p = new Pose2D(DistanceUnit.INCH, 0, 112 - 20, DEGREES, 90);

        double xErr = xTarget - (p.getX(DistanceUnit.INCH) - startX);
        double yErr = yTarget - (p.getY(DistanceUnit.INCH) - startY);

        xCmd = clamp(xErr * kP_XY, -MAX_POWER, MAX_POWER);
        yCmd = clamp(yErr * kP_XY, -MAX_POWER, MAX_POWER);

        swerve.drive(yCmd, xCmd, 0, true);

        if (abs(xErr) < POS_TOL_IN && abs(yErr) < POS_TOL_IN) {
            swerve.drive(0, 0, 0, true);
        }
    }

    public double now() {
        return System.currentTimeMillis() / 1000.0;
    }

    private double clamp(double v, double min, double max) {
        return max(min, min(max, v));
    }

    public void square() {
        if (intake.isSpinning()) {
            intake.stop();
        } else {
            intake.start();
        }
    }

    public void cross() {
        autoShoot = true;

        flywheelRequested = true;
        flywheel.initiateSpinning(false);
        flywheel.resetStabilityTimer();
        turretAutoEnabled = true;
        shotOnce = false;
    }

    public void circle() {
        flywheelRequested = false;
        autoShoot = false;
        transfer.stop();
        flywheel.stop();
        turretAutoEnabled = false;
    }

    public void triangle() {
        flywheelRequested = true;
        flywheel.initiateSpinning(true);
    }
}