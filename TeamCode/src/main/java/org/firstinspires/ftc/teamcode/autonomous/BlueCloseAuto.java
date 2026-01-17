package org.firstinspires.ftc.teamcode.autonomous;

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

@Autonomous(name = "Blue Close Auto")
@Config
public class BlueCloseAuto extends OpMode {

    /* ===== TUNABLES ===== */
    public static double kP_XY = 0.01;
    public static double kP_heading = 0.005;
    public static double MAX_POWER = 1;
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
    private double rxCmd = 0;

    boolean autoShoot = false;
    boolean flywheelRequested = false;
    private boolean turretAutoEnabled = false;
    private boolean initialized = false;

    public static double flywheelS = 0.4;
    public static double flywheelV = 0.006;
    public static double flywheelTPS = 1000;
    public static double turretKp = 0.0005;
    boolean initTargetSet = false;
    boolean overrideTransfer = false;
    public static Pose2D savedPose;

    @Override
    public void init() {
        swerve = new SwerveDrivetrain(hardwareMap, gamepad1, gamepad2);

        setRobotCentricTargetInit(-57, -25);
        driveToTargetInit(true);

        odo = new PinpointWrapper(
                hardwareMap,
                new Pose2D(DistanceUnit.INCH, 0, 144 - 20, AngleUnit.DEGREES, 90)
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
    public void init_loop() {
        if (!initTargetSet) {
            setRobotCentricTargetInit(-57, -25);
            initTargetSet = true;
        }
        driveToTargetInit(true);
    }

    @Override
    public void start() {
        limelight.start();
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

        double distance = pow(robotX, 2) + pow(144 - robotY, 2) + pow(45, 2);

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

        if (overrideTransfer) {
            transfer.start();
        }

        switch (step) {
            case 1: // DIAGONAL
                if (!started) {
                    turretAutoEnabled = true;
                    triangle();
                    square();
                    setRobotCentricTarget(-54, -25);
                    started = true;
                }

                if (driveToTarget(false)) {
                    cross();
                    waitStartTime = now();
                    started = false;
                    step = 2;
                }
                break;

            case 2: // WAIT
                turnToStraight();

                if (now() - waitStartTime >= 2.5) {
                    overrideTransfer = true;
                }

                if (now() - waitStartTime >= 3.0) {
                    circle();
                    setRobotCentricTarget(0, -36);
                    started = true;
                    step = 3;
                }
                break;

            case 3: // FORWARD
                if (!started) {
                    setRobotCentricTarget(0, -36);
                    started = true;
                }

                if (driveToTarget(false)) {
                    waitStartTime = now();
                    started = false;
                    step = 4;
                }
                break;

            case 4: // WAIT 0.5 SEC
                if (now() - waitStartTime >= 0.5) {
                    turretAutoEnabled = true;
                    triangle();
                    setRobotCentricTarget(0, 36);
                    started = true;
                    step = 5;
                }
                break;

            case 5: // BACKWARD 6
                if (!started) {
                    turretAutoEnabled = true;
                    triangle();
                    setRobotCentricTarget(0, 36);
                    started = true;
                }

                if (driveToTarget(false)) {
                    cross();
                    waitStartTime = now();
                    started = false;
                    step = 6;
                }
                break;

            case 6: // WAIT
                turnToStraight();

                if (now() - waitStartTime >= 2.5) {
                    overrideTransfer = true;
                }

                if (now() - waitStartTime >= 3.0) {
                    circle();
                    setRobotCentricTarget(-29.5, 0);
                    started = true;
                    step = 7;
                }
                break;

            case 7: // STRAFE TO 2ND
                if (!started) {
                    setRobotCentricTarget(-29.5, 0);
                    started = true;
                }

                if (driveToTarget(false)) {
                    started = false;
                    step = 8;
                }
                break;

            case 8: // FORWARD
                if (!started) {
                    setRobotCentricTarget(0, -44);
                    started = true;
                }

                if (driveToTarget(false)) {
                    waitStartTime = now();
                    started = false;
                    step = 9;
                }
                break;

            case 9: // WAIT 0.5 SEC
                if (now() - waitStartTime >= 0.5) {
                    turretAutoEnabled = true;
                    triangle();
                    setRobotCentricTarget(0, 20);
                    started = true;
                    step = 10;
                }
                break;

            case 10: // WAIT 0.5 SEC
                if (!started) {
                    turretAutoEnabled = true;
                    triangle();
                    setRobotCentricTarget(0, 20);
                    started = true;
                }

                if (driveToTarget(false)) {
                    started = false;
                    step = 11;
                }
                break;

            case 11: // BACKWARD 9
                if (!started) {
                    turretAutoEnabled = true;
                    triangle();
                    setRobotCentricTarget(29.5, 30);
                    started = true;
                }

                if (driveToTarget(false)) {
                    cross();
                    waitStartTime = now();
                    started = false;
                    step = 12;
                }
                break;

            case 12: // WAIT
                turnToStraight();

                if (now() - waitStartTime >= 2.5) {
                    overrideTransfer = true;
                }

                if (now() - waitStartTime >= 3.0) {
                    circle();
                    setRobotCentricTarget(-58, 0);
                    started = true;
                    step = 13;
                }
                break;

            case 13: // STRAFE TO 3RD
                if (!started) {
                    setRobotCentricTarget(-58, 0);
                    started = true;
                }

                if (driveToTarget(false)) {
                    started = false;
                    step = 14;
                }
                break;

            case 14: // FORWARD
                if (!started) {
                    setRobotCentricTarget(0, -39);
                    started = true;
                }

                if (driveToTarget(false)) {
                    started = false;
                    step = 15;
                }
                break;

            case 15: // BACKWARD 12
                if (!started) {
                    turretAutoEnabled = true;
                    triangle();
                    setRobotCentricTarget(59, 39);
                    started = true;
                }

                if (driveToTarget(false)) {
                    cross();
                    waitStartTime = now();
                    started = false;
                    step = 16;
                }
                break;

            case 16: // WAIT
                turnToStraight();

                if (now() - waitStartTime >= 2.5) {
                    overrideTransfer = true;
                }

                if (now() - waitStartTime >= 3.0) {
                    circle();
                    started = true;
                    step = 17;
                }
                break;

            case 17: // DONE
                square();
                swerve.drive(0, 0, 0, false);
                break;
        }

        LLResult ll = limelight.getLatestResult();
        telemetry.addData("Limelight valid", ll != null && ll.isValid());
        if (ll != null) telemetry.addData("Limelight tx", ll.getTx());

        double turretTargetAngle =
                turret.calculateTargetAngleBlue(robotX, robotY, robotHeading);

        if (turretAutoEnabled) {
            if (ll != null && ll.isValid()) {
                turret.updateFromTx(ll.getTx());
            } else {
                turret.setPosition(
                        turret.positionFromAngle(turretTargetAngle));
            }
        } else {
            turret.setPosition(
                    turret.positionFromAngle(turretTargetAngle)
            );
        }

        Pose2D pos = odo.getRobotPos();

        swerve.telemMotorSpeeds(telemetry);
        telemetry.addData("Step", step);
        telemetry.addData("xCmd", xCmd);
        telemetry.addData("yCmd", yCmd);
        telemetry.addData("heading", pos.getHeading(DEGREES));

        telemetry.update();
    }

    @Override
    public void stop() {
        if (odo != null) {
            savedPose = odo.getRobotPos();
        }
    }

    private void setRobotCentricTarget(double xInches, double yInches) {
        Pose2D p = odo.getRobotPos();
        startX = p.getX(DistanceUnit.INCH);
        startY = p.getY(DistanceUnit.INCH);
        xTarget = xInches;
        yTarget = yInches;
    }



    private boolean driveToTarget(boolean stop) {
        Pose2D p = odo.getRobotPos();

        double xErr = xTarget - (p.getX(DistanceUnit.INCH) - startX);
        double yErr = yTarget - (p.getY(DistanceUnit.INCH) - startY);

        xCmd = clamp(xErr * kP_XY, -MAX_POWER, MAX_POWER);
        yCmd = clamp(yErr * kP_XY, -MAX_POWER, MAX_POWER);

        swerve.drive(yCmd, xCmd, 0, stop);

        if (abs(xErr) < POS_TOL_IN && abs(yErr) < POS_TOL_IN) {
            swerve.drive(0, 0, 0, stop);
            return true;
        }
        return false;
    }

    private boolean turnToStraight() {
        Pose2D p = odo.getRobotPos();

        double headingErr = (p.getHeading(DEGREES) - 90);

        rxCmd = clamp(headingErr * kP_heading, -MAX_POWER, MAX_POWER);

        swerve.drive(0, 0, rxCmd, false);

        if (abs(headingErr) < 1) {
            swerve.drive(0, 0, 0, false);
            return true;
        }
        return false;
    }

    private void setRobotCentricTargetInit(double xInches, double yInches) {
        Pose2D p = new Pose2D(DistanceUnit.INCH, 0, 144 - 20, DEGREES, 90);
        startX = p.getX(DistanceUnit.INCH);
        startY = p.getY(DistanceUnit.INCH);
        xTarget = xInches;
        yTarget = yInches;
    }



    private boolean driveToTargetInit(boolean stop) {
        Pose2D p = new Pose2D(DistanceUnit.INCH, 0, 144 - 20, DEGREES, 90);

        double xErr = xTarget + (p.getX(DistanceUnit.INCH) - startX);
        double yErr = yTarget + (p.getY(DistanceUnit.INCH) - startY);

        xCmd = clamp(xErr * kP_XY, -MAX_POWER, MAX_POWER);
        yCmd = clamp(yErr * kP_XY, -MAX_POWER, MAX_POWER);

        swerve.drive(yCmd, xCmd, 0, stop);

        if (abs(xErr) < POS_TOL_IN && abs(yErr) < POS_TOL_IN) {
            swerve.drive(0, 0, 0, stop);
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
        overrideTransfer = false;
    }

    private void triangle() {
        flywheelRequested = true;
        flywheel.initiateSpinning(true);
    }
}
