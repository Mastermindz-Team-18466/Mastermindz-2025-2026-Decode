package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES;
import static org.firstinspires.ftc.teamcode.subsystems.SwerveDrivetrain.STICK_DEAD;

import static java.lang.Math.abs;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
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
            new Pose2D(DistanceUnit.INCH, 0, 112 - 20, DEGREES, 180);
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
    public static double flywheelS = 0.4;
    public static double flywheelV = 0.006;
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
    int lloffset = 0;
    double currentLock = 0.45;
    public static double stopSpeed = 0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        flywheel = new Flywheel(hardwareMap, flywheelS, flywheelV, 0.03, 0);
        flywheel.reset();

        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap, stopSpeed);
        hood = new Hood(hardwareMap);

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

        minimumRPM = 1100;
    }

    @Override
    public void init_loop() {
        odo.updateInitDelay();
    }

    @Override
    public void start() {
        limelight.start();
    }

    @Override
    public void loop() {
        boolean isSpinning = flywheel.shouldBeSpinning();
        wasFlywheelSpinning = isSpinning;

        if (!initialized) {
            hood.setPosition(0);
            initialized = true;
        }

        odo.updateInitDelay();

        odo.readPinpoint();

        flywheel.updateCoefficients(flywheelS, flywheelV, 0.03, 0);

        swerve.drive(swerve.deadzone(-gamepad1.left_stick_y, STICK_DEAD),
                swerve.deadzone(gamepad1.left_stick_x, STICK_DEAD),
                swerve.deadzone(gamepad1.right_stick_x, STICK_DEAD), false);

        Pose2D pose = odo.getRobotPos();

        double robotX = pose.getX(DistanceUnit.INCH);
        double robotY = pose.getY(DistanceUnit.INCH);
        double robotHeading = pose.getHeading(DEGREES);

        double distance = Math.pow(robotX, 2) + Math.pow(112 - robotY, 2) + Math.pow(45, 2);

        flywheelTPS = (7.27048 * Math.pow(10, -8)) * Math.pow(distance, 2) + 0.0259069 * distance + 962.92974;

        flywheelTPS = Math.min(1600, Math.max(900, flywheelTPS * .98));

        if (!flywheel.isPreSpooling && autoShoot) {
            flywheel.setTargetVelocity(flywheelTPS);
        } else {
            flywheel.setTargetVelocity(minimumRPM);
        }

        if (currentGamepad2.right_bumper && !previousGamepad2.right_bumper) {
            hood.setPosition(0.05);
            lloffset = 2;
        }

        if (currentGamepad2.left_bumper && !previousGamepad2.left_bumper) {
            hood.setPosition(0);
            lloffset = 0;
        }

        previousGamepad1.copy(currentGamepad1);
        currentGamepad1.copy(gamepad1);

        previousGamepad2.copy(currentGamepad2);
        currentGamepad2.copy(gamepad2);

        double measuredVel = flywheel.getVelocity();
        double power = flywheel.update(flywheel.getTargetVelocity(), measuredVel);

        flywheel.setPower(power);

        if (currentGamepad1.triangle && !previousGamepad1.triangle) {
            minimumRPM = (minimumRPM == 1100) ? 0 : 1100;
            flywheelRequested = true;
            flywheel.initiateSpinning(true);
        }

        if (currentGamepad1.square && !previousGamepad1.square) {
            if (intake.isSpinning()) {
                intake.stop();
            } else {
                intake.start();
            }
        }

        if (currentGamepad1.cross && !previousGamepad1.cross) {
            autoShoot = true;

            flywheelRequested = true;
            flywheel.initiateSpinning(false);
            flywheel.resetStabilityTimer();
            turretAutoEnabled = true;
            shotOnce = false;
        }

        LLResult llresult = limelight.getLatestResult();

        if (currentGamepad1.left_bumper && previousGamepad1.left_bumper) {
            currentLock = (currentLock == 0.45) ? 0.88 : 0.45;
        }

        double turretTargetAngle = currentLock;

        if (!turretLock) {
            turretTargetAngle = turret.calculateTargetAngleBlue(robotX, robotY, robotHeading);
        }

        boolean hasVisionTarget = llresult != null && llresult.isValid();

        if (turretAutoEnabled) {
            if (hasVisionTarget) {
                turret.updateFromTx(llresult.getTx() - lloffset);
                telemetry.addData("LL Target X Offset:", llresult.getTx());
                telemetry.addData("LL Target Y Offset:", llresult.getTy());
            } else {
                turret.holdPosition();
            }
        } else {
            turret.setPosition(turret.positionFromAngle(turretTargetAngle));
        }

        if (flywheelRequested) {
            flywheel.setPower(power);

            if (((autoShoot && flywheel.isReadyToShoot()) || (autoShoot && shotOnce)) && (overrideLL || abs(llresult.getTx() - lloffset) < 1.5)) {
                transfer.start();
                shotOnce = true;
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
        }

        if (currentGamepad1.dpad_up && !previousGamepad1.dpad_up) {
            odo.setPosition(new Pose2D(DistanceUnit.INCH, -5, 100, DEGREES, 45));
            try {
                Thread.sleep(250);
            } catch (InterruptedException e) {
                throw new RuntimeException(e);
            }
        }

        if (currentGamepad2.dpad_up && !previousGamepad2.dpad_up) hood.changePositionBy(0.01);
        if (currentGamepad2.dpad_down && !previousGamepad2.dpad_down) hood.changePositionBy(-0.01);
        if (currentGamepad2.x && !previousGamepad2.x) transfer.reverse();
        if (currentGamepad2.y && !previousGamepad2.y) turretLock = !turretLock;
        if (currentGamepad2.a && !previousGamepad2.a) overrideLL = !overrideLL;

        if (isSpinning && !wasFlywheelSpinning && (turret.getPosition() > 0.9 || turret.getPosition() < 0.1)) {
            gamepad1.rumble(500); // rumble for 500ms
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
        telemetry.update();
    }

    @Override
    public void stop() {
        if (odo != null) {
            savedPose = odo.getRobotPos();
        }
    }
}
