package org.firstinspires.ftc.teamcode.autonomous.base;

import static org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES;
import static org.firstinspires.ftc.teamcode.subsystems.SwerveDrivetrain.STICK_DEAD;
import static java.lang.Math.*;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.SwerveTeleOpRed;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.PinpointWrapper;
import org.firstinspires.ftc.teamcode.subsystems.SwerveDrivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.autonomous.builder.Path;

@Config
public class RedBaseAuto extends OpMode {

    /* ===== TUNABLES ===== */
    public static double kP_XY = 0.04;
    public static double kP_heading = 0.02;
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
    boolean initTargetSet = false;
    public static Pose2D savedPose;

    public Path path;
    // Flywheel
    boolean autoShoot = false;
    public static double flywheelS = 0.25;
    public static double flywheelV = 0.008;
    boolean flywheelRequested = false;
    public static double flywheelTPS = 1000;

    // Turret
    private boolean turretAutoEnabled = false;
    public static double turretKp = 0.0005;

    private boolean initialized = false;
    private boolean wasFlywheelSpinning = false;
    boolean shotOnce = false;
    boolean turretLock = false;
    boolean overrideLL = false;
    public double minimumRPM = 0;
    double lloffset = 0;
    double currentLock = 0.45;
    public static double stopSpeed = 0.2;
    public static double hoodPos = 0.25;
    IMU imu;
    double imuOffset;
    private boolean imuSynced = false;
    double alpha = 0;
    private static double savedHeadingOffset = 0;
    private double headingOffset = 0;
    boolean shotOnceOverride = false;
    boolean clickedCross = false;
    boolean isMoving = false;
    boolean shotOnceSemiOverride = false;
    private static class ZonePreset {
        boolean override;
        boolean semiOverride;

        ZonePreset(boolean override, boolean semiOverride) {
            this.override = override;
            this.semiOverride = semiOverride;
        }
    }
    private ZonePreset closePreset = new ZonePreset(false, true);
    private ZonePreset farPreset   = new ZonePreset(false, true);
    private boolean wasBelowZone = true;
    private boolean isBelowZone = true;
    private long lastRelocalizeTime = 0;
    private static final long RELOCALIZE_INTERVAL_MS = 1000;

    private ElapsedTime carTurnTimer = new ElapsedTime();
    private boolean carTurnStarted = false;

    @Override
    public void init() {
        flywheel = new Flywheel(hardwareMap, flywheelS, flywheelV, 10, 0);
        flywheel.reset();

        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap, stopSpeed);
        hood = new Hood(hardwareMap);

        headingOffset = savedHeadingOffset;

        limelight = hardwareMap.get(Limelight3A.class,("Lemonlight"));
        limelight.pipelineSwitch(0);

        turret = new TurretController(0.445, turretKp, 0.5, hardwareMap);
        turret.setPosition(0.445);

        swerve = new SwerveDrivetrain(hardwareMap, gamepad1, gamepad2);

        imu = hardwareMap.get(IMU.class, "imu");

        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        );
        imu.initialize(parameters);
        imu.resetYaw();
    }
    @Override
    public void init_loop() {
        if (!initTargetSet) {
            setRobotCentricTargetInit(57, -25);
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
        minimumRPM = 2500;

        boolean isSpinning = flywheel.shouldBeSpinning();
        wasFlywheelSpinning = isSpinning;

        if (!initialized) {
            hood.setPosition(0.75);
            initialized = true;
        }

        if (!imuSynced && odo != null) {
            Pose2D pose = odo.getRobotPos();

            if (pose != null) {
                double pinpointHeading = pose.getHeading(DEGREES);
                double rawImuHeading =
                        imu.getRobotYawPitchRollAngles().getYaw(DEGREES);

                imuOffset = pinpointHeading - rawImuHeading;
                imuSynced = true;
            }
        }

        odo.updateInitDelay();

        odo.readPinpoint();

        flywheel.updateCoefficients(flywheelS, flywheelV, 10, 0);

        Pose2D pose = odo.getRobotPos();
        Pose2D vel = odo.getRobotVelocity();
        isMoving = (vel.getX(DistanceUnit.INCH) > 5) || (vel.getY(DistanceUnit.INCH) > 5) || (vel.getHeading(DEGREES) > 5);

        double robotX = pose.getX(DistanceUnit.INCH);
        double robotY = pose.getY(DistanceUnit.INCH);
        double pinpointHeading = pose.getHeading(DEGREES);
        double imuHeading = imu.getRobotYawPitchRollAngles().getYaw(DEGREES) + imuOffset;

        double headingError = normalize(pinpointHeading - imuHeading);

        double robotHeading =
                normalize(imuHeading + (1 - alpha) * headingError + headingOffset);

        double distance = Math.sqrt(Math.pow(robotX, 2) + Math.pow(robotY, 2));

        if (flywheelTPS < 2300) {
            flywheelTPS = 2300;
        }
        if (!flywheel.isPreSpooling && autoShoot) {
            flywheel.setTargetVelocity(flywheelTPS);
        } else {
            flywheel.setTargetVelocity(minimumRPM);
        }

        double unmodDist = pow(robotX, 2) + pow(robotY, 2);

        wasBelowZone = isBelowZone;
        isBelowZone = unmodDist < 10000;

        if (wasBelowZone != isBelowZone) {
            if (isBelowZone) {
                farPreset.override = shotOnceOverride;
                farPreset.semiOverride = shotOnceSemiOverride;

                shotOnceOverride = closePreset.override;
                shotOnceSemiOverride = closePreset.semiOverride;
            } else {
                closePreset.override = shotOnceOverride;
                closePreset.semiOverride = shotOnceSemiOverride;

                shotOnceOverride = farPreset.override;
                shotOnceSemiOverride = farPreset.semiOverride;
            }
        }

        if (isBelowZone) {
            lloffset = 0;
            hoodPos = 0.4;
            flywheelTPS = 0.00000407947 * pow(unmodDist, 2) + 0.0221143 * unmodDist + 1616.81764;
        } else {
            lloffset = -4;
            hoodPos = 0.25;
            flywheelTPS = -0.0000133313 * pow(unmodDist, 2) + 0.498664 * unmodDist - 2240.78111;
        }

        double measuredVel = flywheel.getVelocity();
        double power = flywheel.update(flywheel.getTargetVelocity(), measuredVel);

        flywheel.setPower(power);

        LLResult llresult = limelight.getLatestResult();

        double turretTargetAngle = currentLock;

        if (!turretLock) {
            turretTargetAngle = turret.calculateTargetAngleRed(robotX, robotY, robotHeading, odo.getRobotVelocity());
        }

        long currentTime = System.currentTimeMillis();

        boolean hasVisionTarget = llresult != null && llresult.isValid();

        if (hasVisionTarget) {
            if (currentTime - lastRelocalizeTime > RELOCALIZE_INTERVAL_MS && clickedCross) {
                headingOffset += (llresult.getTx() - lloffset);
                lastRelocalizeTime = currentTime;
            }
        }

        if (turretAutoEnabled && hasVisionTarget && turretLock) {
            turret.updateFromTx(llresult.getTx());
        } else {
            turret.setPosition(turret.positionFromAngle(turretTargetAngle));
        }

        if (flywheelRequested) {
            flywheel.setPower(power);

            if (autoShoot) {
                if (shotOnceOverride && flywheel.isReadyToShoot(flywheelTPS)) {
                    transfer.start();
                    shotOnce = true;
                } else if (shotOnceSemiOverride && flywheel.isReadyToShootSlow(flywheelTPS)) {
                    transfer.start();
                    shotOnce = true;
                } else if (!shotOnceOverride && !shotOnceSemiOverride && (flywheel.isReadyToShoot(flywheelTPS) || shotOnce)) {
                    transfer.start();
                    shotOnce = true;
                } else {
                    transfer.stop(stopSpeed);
                }
            } else {
                transfer.stop(stopSpeed);
            }
        } else {
            transfer.stop(stopSpeed);
            turretAutoEnabled = false;
        }

        hood.setPosition(hoodPos);

        if (isSpinning && !wasFlywheelSpinning && (turret.getPosition() > 0.9 || turret.getPosition() < 0.1)) {
            gamepad1.rumble(500);
        }

        telemetry.addData("Velocity: ", measuredVel);
        telemetry.addData("Target: ", flywheel.getTargetVelocity());
        telemetry.addData("AutoShoot: ", autoShoot);
        telemetry.addData("Flywheel Ready?: ", flywheel.isReadyToShoot());
        telemetry.addData("Turret: ", turret.getPosition());
        telemetry.addData("Turret Auto Align: ", turretAutoEnabled);
        telemetry.addData("Robot X (in)", robotX);
        telemetry.addData("Robot Y (in)", robotY);
        telemetry.addData("Robot Heading (deg)", robotHeading);
        telemetry.addData("Target Turret Angle (deg)", turretTargetAngle);
        telemetry.addData("Target Turret Position", turret.positionFromAngle(turretTargetAngle));
        telemetry.addData("Hood", hoodPos);
        telemetry.addData("Offset", lloffset);
        telemetry.addData("Robot Vel X", odo.getRobotVelocity().getX(DistanceUnit.INCH));
        telemetry.addData("Robot Vel Y", odo.getRobotVelocity().getY(DistanceUnit.INCH));
        telemetry.addData("Robot Offset Heading", headingOffset);
        telemetry.addData("ShotOnceOverride", shotOnceOverride);
        telemetry.addData("ShotOnceOverrideSemi", shotOnceSemiOverride);
        telemetry.addData("Robot Offset Heading", headingOffset);
        if (llresult != null) {
            telemetry.addData("LL Target X Offset:", llresult.getTx());
        }
        telemetry.update();
    }

    private double normalize(double angle) {
        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;
        return angle;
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

        double xErr = xTarget + (p.getX(DistanceUnit.INCH) - startX);
        double yErr = yTarget + (p.getY(DistanceUnit.INCH) - startY);

        if (slowDown) {
            xCmd = clamp(xErr * kP_XY * 0.5, -0.7, 0.7);
            yCmd = clamp(yErr * kP_XY * 0.5, -0.7, 0.7);
        } else {
            xCmd = clamp(xErr * kP_XY, -MAX_POWER, MAX_POWER);
            yCmd = clamp(yErr * kP_XY, -MAX_POWER, MAX_POWER);
        }

        swerve.drive(yCmd, xCmd, 0, stop, 0);

        if (abs(xErr) < POS_TOL_IN && abs(yErr) < POS_TOL_IN) {
            swerve.drive(0, 0, 0, stop, 0);
            return true;
        }
        return false;
    }

    public boolean carTurn(double sec) {

        // Start timer once
        if (!carTurnStarted) {
            carTurnTimer.reset();
            carTurnStarted = true;
        }

        // Keep turning
        swerve.drive(0, 1, -1, false, 1);

        // Check time
        if (carTurnTimer.seconds() >= sec) {
            swerve.drive(0, 0, 0, false, 0); // stop
            carTurnStarted = false;          // allow reuse
            return true;
        }

        return false;
    }
    public boolean turnToStraight(double kP) {
        Pose2D p = odo.getRobotPos();

        double headingErr = (p.getHeading(DEGREES) + headingOffset + 90);

        rxCmd = clamp(headingErr * kP, -MAX_POWER, MAX_POWER);

        swerve.drive(0, 0, rxCmd, false, 0);

        if (abs(headingErr) < 5) {
            swerve.drive(0, 0, 0, false, 0);
            return true;
        }
        return false;
    }

    public boolean turnTo180() {
        Pose2D p = odo.getRobotPos();

        double headingErr = (p.getHeading(DEGREES) + headingOffset + 170);

        rxCmd = clamp(headingErr * 0.005, -MAX_POWER, MAX_POWER);

        swerve.drive(0, 0, rxCmd, false, 0);

        if (abs(headingErr) < 5) {
            swerve.drive(0, 0, 0, false, 0);
            return true;
        }
        return false;
    }

    protected void setRobotCentricTargetInit(double xInches, double yInches) {
        Pose2D p = new Pose2D(DistanceUnit.INCH, 0, 20, DEGREES, -90);
        startX = p.getX(DistanceUnit.INCH);
        startY = p.getY(DistanceUnit.INCH);
        xTarget = xInches;
        yTarget = yInches;
    }



    protected void driveToTargetInit() {
        Pose2D p = new Pose2D(DistanceUnit.INCH, 0, 20, DEGREES, -90);

        double xErr = xTarget + (p.getX(DistanceUnit.INCH) - startX);
        double yErr = yTarget + (p.getY(DistanceUnit.INCH) - startY);

        xCmd = clamp(xErr * kP_XY, -MAX_POWER, MAX_POWER);
        yCmd = clamp(yErr * kP_XY, -MAX_POWER, MAX_POWER);

        swerve.drive(yCmd, xCmd, 0, true, 0);

        if (abs(xErr) < POS_TOL_IN && abs(yErr) < POS_TOL_IN) {
            swerve.drive(0, 0, 0, true, 0);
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
        clickedCross = true;

        flywheelRequested = true;
        flywheel.initiateSpinning(false);
        flywheel.resetStabilityTimer();

        shotOnce = false;
    }

    public void circle() {
        gamepad1.rumble(500);
        flywheelRequested = false;
        autoShoot = false;
        transfer.stop(stopSpeed);
        turretAutoEnabled = false;
        shotOnce = false;
        clickedCross = false;
    }

    public void triangle() {
        turretLock = !turretLock;
    }
}