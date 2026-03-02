package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES;
import static org.firstinspires.ftc.teamcode.subsystems.SwerveDrivetrain.STICK_DEAD;

import static java.lang.Math.abs;
import static java.lang.Math.pow;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.PinpointWrapper;
import org.firstinspires.ftc.teamcode.subsystems.SwerveDrivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.TurretController;

@TeleOp(name = "TeleOp Blue", group = "Concept")
@Config
public class SwerveTeleOpBlue extends OpMode {
    private static Pose2D savedPose =
            new Pose2D(DistanceUnit.INCH, 0, 130 - 20, DEGREES, 180);
    private Flywheel flywheel;
    private Intake intake;
    private Transfer transfer;
    private SwerveDrivetrain swerve;
    private PinpointWrapper odo;
    private Hood hood;
    private Limelight3A limelight;
    private TurretController turret;

    // Gamepads
    Gamepad currentGamepad1 = new Gamepad();
    Gamepad previousGamepad1 = new Gamepad();
    Gamepad currentGamepad2 = new Gamepad();
    Gamepad previousGamepad2 = new Gamepad();

    // Flywheel
    boolean autoShoot = false;
    public static double flywheelS = 0.25;
    public static double flywheelV = 0.004;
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
    boolean clickedCross = false;
    boolean isMoving = false;
    boolean shotOnceOverride = false;
    boolean shotOnceSemiOverride = false;
    boolean noLL = false;
    private static class ZonePreset {
        boolean override;
        boolean semiOverride;

        ZonePreset(boolean override, boolean semiOverride) {
            this.override = override;
            this.semiOverride = semiOverride;
        }
    }
    private ZonePreset closePreset = new ZonePreset(false, false);
    private ZonePreset farPreset   = new ZonePreset(false, true);
    private boolean wasBelowZone = false;
    private boolean isBelowZone = false;
    private long lastRelocalizeTime = 0;
    private static final long RELOCALIZE_INTERVAL_MS = 2000;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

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

        Pose2D initPose;

        if (gamepad2.cross) {
            odo = new PinpointWrapper(hardwareMap, savedPose);
        } else {
            odo = new PinpointWrapper(hardwareMap);
        }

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
        odo.updateInitDelay();

        if (gamepad2.cross) {
            odo = new PinpointWrapper(hardwareMap, savedPose);
        } else {
            odo = new PinpointWrapper(hardwareMap);
        }
    }

    @Override
    public void start() {
        limelight.start();
    }

    @Override
    public void loop() {
        minimumRPM = flywheelTPS;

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

        swerve.drive(swerve.deadzone(-gamepad1.left_stick_y, STICK_DEAD),
                swerve.deadzone(gamepad1.left_stick_x, STICK_DEAD),
                swerve.deadzone(gamepad1.right_stick_x, STICK_DEAD), false, gamepad1.left_trigger);

        Pose2D pose = odo.getRobotPos();
        Pose2D vel = odo.getRobotVelocity();
        isMoving = (vel.getX(DistanceUnit.INCH) > 5) || (vel.getY(DistanceUnit.INCH) > 5) || (vel.getHeading(DEGREES) > 5);

        double robotX = pose.getX(DistanceUnit.INCH);
        double robotY = pose.getY(DistanceUnit.INCH);
        double pinpointHeading = pose.getHeading(DEGREES);
        double imuHeading = imu.getRobotYawPitchRollAngles().getYaw(DEGREES) + imuOffset;

        if (currentGamepad2.left_bumper && !previousGamepad2.left_bumper) {
            alpha = 1;
        }

        if (currentGamepad2.right_bumper && !previousGamepad2.right_bumper) {
            alpha = 0;
        }

        double headingError = normalize(pinpointHeading - imuHeading);

        double robotHeading =
                normalize(imuHeading + (1 - alpha) * headingError + headingOffset);

        double distance = Math.sqrt(Math.pow(robotX, 2) + Math.pow(130 - robotY, 2));

        if (!flywheel.isPreSpooling && autoShoot) {
            flywheel.setTargetVelocity(flywheelTPS);
        } else {
            flywheel.setTargetVelocity(minimumRPM);
        }

        double unmodDist = pow(robotX, 2) + pow(130 - robotY, 2);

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

        previousGamepad1.copy(currentGamepad1);
        currentGamepad1.copy(gamepad1);

        previousGamepad2.copy(currentGamepad2);
        currentGamepad2.copy(gamepad2);

        if (currentGamepad2.dpad_down && !previousGamepad2.dpad_down) {
            flywheelTPS -= 20;
        }
        if (currentGamepad2.dpad_up && !previousGamepad2.dpad_up) {
            flywheelTPS += 20;
        }
        if (currentGamepad2.dpad_left && !previousGamepad2.dpad_left) {
            hoodPos += 0.05;
        }
        if (currentGamepad2.dpad_right && !previousGamepad2.dpad_right) {
            hoodPos -= 0.05;
        }

        double measuredVel = flywheel.getVelocity();
        double power = flywheel.update(flywheel.getTargetVelocity(), measuredVel);

        flywheel.setPower(power);

        if (currentGamepad1.square && !previousGamepad1.square) {
            if (intake.isSpinning()) {
                intake.stop();
            } else {
                intake.start();
            }
        }

        if (currentGamepad1.cross && !previousGamepad1.cross) {
            autoShoot = true;
            clickedCross = true;

            flywheelRequested = true;
            flywheel.initiateSpinning(false);
            flywheel.resetStabilityTimer();

            turretAutoEnabled = !isMoving;

            shotOnce = false;
        }

        LLResult llresult = limelight.getLatestResult();

        if (currentGamepad1.dpad_up && previousGamepad1.dpad_up) currentLock = 0;
        if (currentGamepad1.dpad_left && previousGamepad1.dpad_left) currentLock = 90;
        if (currentGamepad1.dpad_right && previousGamepad1.dpad_right) currentLock = -90;
        if (currentGamepad1.dpad_down && previousGamepad1.dpad_down) currentLock = 180;

        double turretTargetAngle = currentLock;

        if (!turretLock) {
            turretTargetAngle = turret.calculateTargetAngleBlue(robotX, robotY, robotHeading, odo.getRobotVelocity());
        }

        long currentTime = System.currentTimeMillis();

        boolean hasVisionTarget = llresult != null && llresult.isValid();

        if (turretAutoEnabled && hasVisionTarget && !turretLock && !isMoving && !noLL) {
            if (currentTime - lastRelocalizeTime > RELOCALIZE_INTERVAL_MS || clickedCross) {
                headingOffset += (llresult.getTx() - lloffset);
                lastRelocalizeTime = currentTime;
                clickedCross = false;
            }
        }

        if (turretAutoEnabled && hasVisionTarget && turretLock && !noLL) {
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

        if (currentGamepad1.circle && !previousGamepad1.circle) {
            gamepad1.rumble(500);
            flywheelRequested = false;
            autoShoot = false;
            transfer.stop(stopSpeed);
            turretAutoEnabled = false;
            shotOnce = false;
            clickedCross = false;
        }

        if (currentGamepad1.left_bumper && !previousGamepad1.left_bumper) {
            odo.setPosition(new Pose2D(DistanceUnit.INCH, -8, 137, DEGREES, 51));
            headingOffset = 0;
            try {
                Thread.sleep(250);
            } catch (InterruptedException e) {
                throw new RuntimeException(e);
            }
        }

        if (currentGamepad1.triangle && !previousGamepad1.triangle) {
            turretLock = !turretLock;
        }

        hood.setPosition(hoodPos);

        if (currentGamepad2.x && !previousGamepad2.x) transfer.reverse();
        if (currentGamepad1.right_bumper && !previousGamepad1.right_bumper) {
            if (shotOnceOverride) {
                shotOnceOverride = false;
            } else if (shotOnceSemiOverride) {
                shotOnceSemiOverride = false;
                shotOnceOverride = true;
            } else {
                shotOnceSemiOverride = true;
            }
        }

        if (currentGamepad2.b && !previousGamepad2.b) intake.reverse();
        if (currentGamepad2.y && !previousGamepad2.y) noLL = !noLL;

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

        savedHeadingOffset = headingOffset;
    }
}
