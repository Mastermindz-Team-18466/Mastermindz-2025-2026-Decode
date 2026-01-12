package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "TeleOp", group = "Concept")
@Config
public class SwerveTeleOp extends OpMode {
    private Flywheel flywheel;
    private Intake intake;
    private Transfer transfer;
    private SwerveDrivetrain swerve;
    private GoBildaPinpointDriver odo;
    private Hood hood;
    private Limelight3A limelight;
    private TurretController turret;

    // Gamepads
    Gamepad currentGamepad1 = new Gamepad();
    Gamepad previousGamepad1 = new Gamepad();
    Gamepad currentGamepad2 = new Gamepad();
    Gamepad previousGamepad2 = new Gamepad();

    // flywheel
    public static double flywheelTargetVelocity = 1150;
    boolean autoShoot = false;
    long flywheelInRangeStartTime = 0;
    boolean flywheelStable = false;
    final long STABLE_DELAY_MS = 250; // 1 second
    boolean isPreSpooled = false;
    public static double flywheelS = 0.4;
    public static double flywheelV = 0.0063;
    private FlywheelPID flywheelController;

    // Turret
    double targetTurretAngle = 0;
    private boolean turretAutoEnabled = false;

    // Odometry
    private boolean poseInitialized = false;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        flywheel = new Flywheel(hardwareMap);
        flywheelController = new FlywheelPID(flywheelS, flywheelV, 0, 0);
        flywheelController.reset();

        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        hood = new Hood(hardwareMap);

        limelight = hardwareMap.get(Limelight3A.class,("Lemonlight"));
        limelight.pipelineSwitch(0);

        turret = new TurretController(0.445, 0.000015, 0.5, hardwareMap);
        turret.setPosition(0.445);

        swerve = new SwerveDrivetrain(hardwareMap, gamepad1, gamepad2);

        odo = hardwareMap.get(GoBildaPinpointDriver.class, "pin");
        odo.resetPosAndIMU();
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        odo.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
        odo.setOffsets(-190, -190, DistanceUnit.MM);
    }

    @Override
    public void start() {
        limelight.start();
    }

    @Override
    public void loop() {
        if (!poseInitialized) {
            hood.setPosition(0);
            odo.setPosition(new Pose2D(DistanceUnit.INCH, 0, 20, AngleUnit.DEGREES, 180));
            poseInitialized = true;
        }

        odo.update();

        flywheelController.updateCoefficients(flywheelS, flywheelV, 0, 0);

        swerve.drive();

        Pose2D pose = odo.getPosition();

        double robotX = pose.getX(DistanceUnit.INCH);
        double robotY = pose.getY(DistanceUnit.INCH);
        double robotHeading = pose.getHeading(DEGREES);

        double turretPosition = turret.calculateRoughPositionFromOdometry(robotX, robotY, robotHeading);

        if (!turretAutoEnabled) {
            turret.setPosition(turretPosition);
        }

        previousGamepad1.copy(currentGamepad1);
        currentGamepad1.copy(gamepad1);

        previousGamepad2.copy(currentGamepad2);
        currentGamepad2.copy(gamepad2);

        double measuredVel = flywheel.getVelocity();
        double power = flywheelController.update(flywheelTargetVelocity, measuredVel);

        flywheel.setPower(power);

        if (currentGamepad1.triangle && !previousGamepad1.triangle) {
            flywheelInRangeStartTime = 0;
            flywheelStable = false;
            isPreSpooled = true;
        }

        if (currentGamepad1.circle && !previousGamepad1.circle) {
            flywheelTargetVelocity = 1150;
            autoShoot = false;
            flywheelInRangeStartTime = 0;
            flywheelStable = false;
            transfer.stop();
            isPreSpooled = false;

            turretAutoEnabled = false;
        }

        if (currentGamepad1.square && !previousGamepad1.square) {
            if (intake.isSpinning()) {
                intake.stop();
            } else {
                intake.start();
            }
        }

        if (currentGamepad1.cross && !previousGamepad1.cross) {
            turretAutoEnabled = true;
            autoShoot = !autoShoot;
        }

        if (autoShoot) {
            if (measuredVel > flywheelTargetVelocity - 100 && measuredVel < flywheelTargetVelocity + 100) {
                if (flywheelInRangeStartTime == 0) {
                    flywheelInRangeStartTime = System.currentTimeMillis();
                } else if (System.currentTimeMillis() - flywheelInRangeStartTime >= STABLE_DELAY_MS) {
                    flywheelStable = true;
                }
            } else {
                flywheelInRangeStartTime = 0;
                flywheelStable = false;
            }

            if (flywheelStable) {
                transfer.start();
            } else {
                transfer.stop();
            }
        } else {
            transfer.stop();
            flywheelInRangeStartTime = 0;
            flywheelStable = false;
        }

        if (currentGamepad2.dpad_up && !previousGamepad2.dpad_up) {
            hood.setPosition(hood.getPosition() + 0.01);
        }

        if (currentGamepad2.dpad_down && !previousGamepad2.dpad_down) {
            hood.setPosition(hood.getPosition() - 0.01);
        }

        if (currentGamepad2.dpad_left && !previousGamepad2.dpad_left) {
            turret.setPosition(turret.getPosition() - 0.05);
        }

        if (currentGamepad2.dpad_right && !previousGamepad2.dpad_right) {
            turret.setPosition(turret.getPosition() + 0.05);
        }

        if (currentGamepad2.left_bumper && !previousGamepad2.left_bumper) {
            turret.setPosition(0);
        }

        if (currentGamepad2.right_bumper && !previousGamepad2.right_bumper) {
            turret.setPosition(1);
        }

        if (currentGamepad2.triangle && !previousGamepad2.triangle) flywheelTargetVelocity += 50;
        if (currentGamepad2.cross && !previousGamepad2.cross) flywheelTargetVelocity -= 50;
        if (currentGamepad2.square && !previousGamepad2.square) flywheelTargetVelocity -= 200;
        if (currentGamepad2.circle && !previousGamepad2.circle) flywheelTargetVelocity += 200;

        LLResult llresult = limelight.getLatestResult();

        if (llresult != null && llresult.isValid() && turretAutoEnabled){
            double tx = llresult.getTx();
            turret.updateFromTx(tx);
            telemetry.addData("LL Target X Offset:", llresult.getTx());
            telemetry.addData("LL Target Y Offset:", llresult.getTy());
        }

        telemetry.addData("Velocity: ", measuredVel);
        telemetry.addData("Target: ", flywheelTargetVelocity);
        telemetry.addData("AutoShoot: ", autoShoot);
        telemetry.addData("flywheel Stable: ", flywheelStable);
        telemetry.addData("Turret: ", turret.getPosition());
        telemetry.addData("Robot X (in)", robotX);
        telemetry.addData("Robot Y (in)", robotY);
        telemetry.addData("Robot Heading (deg)", robotHeading);
        telemetry.addData("Target Turret Angle (deg)", targetTurretAngle);
        telemetry.update();
    }
}
