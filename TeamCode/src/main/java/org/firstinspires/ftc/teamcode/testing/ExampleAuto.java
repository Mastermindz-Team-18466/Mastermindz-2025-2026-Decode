package org.firstinspires.ftc.teamcode.testing;

import static org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES;
import static java.lang.Math.*;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Flywheel;
import org.firstinspires.ftc.teamcode.Hood;
import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.PinpointWrapper;
import org.firstinspires.ftc.teamcode.SwerveDrivetrain;
import org.firstinspires.ftc.teamcode.Transfer;
import org.firstinspires.ftc.teamcode.TurretController;

@Autonomous(name = "Robot-Centric Auto (Steps)")
@Config
public class ExampleAuto extends OpMode {

    /* ===== TUNABLES ===== */
    public static double kP_XY = 0.01;
    public static double MAX_POWER = 0.75;
    public static double POS_TOL_IN = 10;

    /* ===== HARDWARE ===== */
    private SwerveDrivetrain swerve;
    private PinpointWrapper odo;
    private Intake intake;
    private TurretController turret;
    private Limelight3A limelight;
    private Flywheel flywheel;
    private Transfer transfer;
    private Hood hood;

    /* ===== STEP MACHINE ===== */
    private int step = 1;
    private boolean started = false;
    private double waitStartTime = 0;

    /* ===== TARGETS ===== */
    private double xTarget = 0;
    private double yTarget = 0;
    private double startX = 0;
    private double startY = 0;

    /* ===== DRIVE COMMANDS ===== */
    private double xCmd = 0;
    private double yCmd = 0;

    boolean autoShoot = false;
    boolean flywheelRequested = false;
    private boolean turretAutoEnabled = false;
    private boolean initialized = false;

    public static double flywheelS = 0.4;
    public static double flywheelV = 0.006;
    public static double flywheelTPS = 1000;
    public static double turretKp = 0.0005;

    @Override
    public void init() {
        swerve = new SwerveDrivetrain(hardwareMap, gamepad1, gamepad2);

        odo = new PinpointWrapper(
                hardwareMap,
                new Pose2D(DistanceUnit.INCH, 0, 20, AngleUnit.DEGREES, -90)
        );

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
    public void loop() {

        if (!initialized) {
            hood.setPosition(0);
            initialized = true;
        }

        odo.updateInitDelay();
        odo.readPinpoint();

        flywheel.updateCoefficients(flywheelS, flywheelV, 0.03, 0);

        Pose2D p = odo.getRobotPos();
        double robotX = p.getX(DistanceUnit.INCH);
        double robotY = p.getY(DistanceUnit.INCH);
        double robotHeading = p.getHeading(DEGREES);

        double distance = pow(robotX, 2) + pow(robotY, 2) + pow(45, 2);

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

        if (flywheelRequested) {
            flywheel.setPower(power);
            if (autoShoot && flywheel.isReadyToShoot()) {
                transfer.start();
            } else {
                transfer.stop();
            }
        } else {
            flywheel.stop();
            transfer.stop();
            turretAutoEnabled = false;
        }

        switch (step) {

            case 1: // DIAGONAL
                if (!started) {
                    square();
                    setRobotCentricTarget(57, -20);
                    started = true;
                }

                if (driveToTarget()) {
                    cross();
                    waitStartTime = now();
                    started = false;
                    step = 2;
                }
                break;

            case 2: // WAIT
                if (now() - waitStartTime >= 3.0) {
                    circle();
                    setRobotCentricTarget(0, 45);
                    started = true;
                    step = 3;
                }
                break;

            case 3: // FORWARD
                if (!started) {
                    setRobotCentricTarget(0, 45);
                    started = true;
                }

                if (driveToTarget()) {
                    started = false;
                    step = 4;
                }
                break;

            case 4: // DONE
                square();
                swerve.drive(0, 0, 0);
                break;
        }

        LLResult ll = limelight.getLatestResult();
        double turretTargetAngle =
                turret.calculateTargetAngle(robotX, robotY, robotHeading);

        if (turretAutoEnabled) {
            if (ll != null && ll.isValid()) {
                turret.updateFromTx(ll.getTx());
            } else {
                turret.holdPosition();
            }
        } else {
            turret.setPosition(
                    turret.positionFromAngle(turretTargetAngle)
            );
        }

        swerve.telemMotorSpeeds(telemetry);
        telemetry.addData("Step", step);
        telemetry.addData("xCmd", xCmd);
        telemetry.addData("yCmd", yCmd);
        telemetry.update();
    }

    private void setRobotCentricTarget(double xInches, double yInches) {
        Pose2D p = odo.getRobotPos();
        startX = p.getX(DistanceUnit.INCH);
        startY = p.getY(DistanceUnit.INCH);
        xTarget = xInches;
        yTarget = yInches;
    }

    private boolean driveToTarget() {
        Pose2D p = odo.getRobotPos();

        double xErr = xTarget + (p.getX(DistanceUnit.INCH) - startX);
        double yErr = yTarget + (p.getY(DistanceUnit.INCH) - startY);

        xCmd = clamp(xErr * kP_XY, -MAX_POWER, MAX_POWER);
        yCmd = clamp(yErr * kP_XY, -MAX_POWER, MAX_POWER);

        swerve.drive(yCmd, xCmd, 0);

        if (abs(xErr) < POS_TOL_IN && abs(yErr) < POS_TOL_IN) {
            swerve.drive(0, 0, 0);
            return true;
        }
        return false;
    }

    private double now() {
        return System.currentTimeMillis() / 1000.0;
    }

    private double clamp(double v, double min, double max) {
        return max(min, min(max, v));
    }

    private void square() {
        if (intake.isSpinning()) intake.stop();
        else intake.start();
    }

    private void cross() {
        autoShoot = !autoShoot;

        if (autoShoot) {
            flywheelRequested = true;
            flywheel.initiateSpinning(false);
            flywheel.resetStabilityTimer();
            turretAutoEnabled = true;
        } else {
            transfer.stop();
            turretAutoEnabled = false;
        }
    }

    private void circle() {
        flywheelRequested = false;
        autoShoot = false;
        transfer.stop();
        flywheel.stop();
        turretAutoEnabled = false;
    }
}
