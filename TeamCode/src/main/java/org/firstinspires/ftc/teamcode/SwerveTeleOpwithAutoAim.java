package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "TeleOp", group = "Concept")
@Config
public class SwerveTeleOpwithAutoAim extends OpMode {

    private DcMotorEx top_shooter;
    private DcMotorEx bottom_shooter;
    private DcMotorEx intake;
    private DcMotorEx transfer;
    private SwerveDrivetrain swerve;

    private GoBildaPinpointDriver odo;

    Gamepad currentGamepad1 = new Gamepad();
    Gamepad previousGamepad1 = new Gamepad();
    Gamepad currentGamepad2 = new Gamepad();
    Gamepad previousGamepad2 = new Gamepad();

    private Servo turret_1;
    private Servo turret_2;
    private Servo hood;

    public static double hood_start = 0;
    public static double hood_end = 1;
    public static double target = 0;

    boolean auto_hold = false;
    boolean auto_shoot = false;

    long shooterInRangeStartTime = 0;
    boolean shooterStable = false;
    final long STABLE_DELAY_MS = 250;
    boolean isPreSpooled = false;
    double targetTurretAngleDeg = 0;
    double targetTurretServoPos = 0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        top_shooter = hardwareMap.get(DcMotorEx.class, "topShooter");
        bottom_shooter = hardwareMap.get(DcMotorEx.class, "bottomShooter");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");

        turret_1 = hardwareMap.get(Servo.class, "turretLeft");
        turret_2 = hardwareMap.get(Servo.class, "turretRight");
        hood = hardwareMap.get(Servo.class, "hood");

        top_shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        bottom_shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);

        hood.setPosition(hood_start);

        top_shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bottom_shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        turret_1.setPosition(0);
        turret_2.setPosition(0);

        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");
        odo.setOffsets(-84.0, -168.0, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
        odo.resetPosAndIMU();

        swerve = new SwerveDrivetrain(hardwareMap, gamepad1, gamepad2);
    }

    @Override
    public void loop() {

        swerve.drive();
        odo.update();

        previousGamepad1.copy(currentGamepad1);
        currentGamepad1.copy(gamepad1);

        previousGamepad2.copy(currentGamepad2);
        currentGamepad2.copy(gamepad2);

        if (currentGamepad1.triangle && !previousGamepad1.triangle) {
            double tps = target * top_shooter.getMotorType().getTicksPerRev() / 60.0;
            top_shooter.setVelocity(-tps);
            bottom_shooter.setVelocity(-tps);
            shooterInRangeStartTime = 0;
            shooterStable = false;
            isPreSpooled = true;
        }

        if (currentGamepad1.circle && !previousGamepad1.circle) {
            top_shooter.setPower(0);
            bottom_shooter.setPower(0);
            auto_shoot = false;
            shooterInRangeStartTime = 0;
            shooterStable = false;
            transfer.setPower(0);
            isPreSpooled = false;
        }

        if (currentGamepad1.square && !previousGamepad1.square) {
            intake.setPower(intake.getPower() == -1 ? 0 : -1);
        }

        if (currentGamepad1.cross && !previousGamepad1.cross) {
            if (!isPreSpooled) {
                double tps = target * top_shooter.getMotorType().getTicksPerRev() / 60.0;
                top_shooter.setVelocity(-tps);
                bottom_shooter.setVelocity(-tps);
                shooterInRangeStartTime = 0;
                shooterStable = false;
            }
            auto_shoot = !auto_shoot;
        }

        if (auto_shoot) {
            double topVelocityDeg = top_shooter.getVelocity(AngleUnit.DEGREES) / 6;
            if (Math.abs(topVelocityDeg + target) < 1) {
                if (shooterInRangeStartTime == 0)
                    shooterInRangeStartTime = System.currentTimeMillis();
                else if (System.currentTimeMillis() - shooterInRangeStartTime >= STABLE_DELAY_MS)
                    shooterStable = true;
            } else {
                shooterInRangeStartTime = 0;
                shooterStable = false;
            }
            transfer.setPower(shooterStable ? -1 : 0);
        } else {
            transfer.setPower(0);
            shooterStable = false;
        }

        if (currentGamepad2.dpad_up && !previousGamepad2.dpad_up)
            hood.setPosition(hood.getPosition() + 0.01);

        if (currentGamepad2.dpad_down && !previousGamepad2.dpad_down)
            hood.setPosition(hood.getPosition() - 0.01);

        if (currentGamepad2.dpad_left && !previousGamepad2.dpad_left) {
            turret_1.setPosition(turret_1.getPosition() - 0.01);
            turret_2.setPosition(turret_2.getPosition() - 0.01);
        }

        if (currentGamepad2.dpad_right && !previousGamepad2.dpad_right) {
            turret_1.setPosition(turret_1.getPosition() + 0.01);
            turret_2.setPosition(turret_2.getPosition() + 0.01);
        }

        if (currentGamepad1.dpad_up && !previousGamepad1.dpad_up) {

            Pose2D pose = odo.getPosition();

            double robotX = pose.getX(DistanceUnit.MM);
            double robotY = pose.getY(DistanceUnit.MM);
            double robotHeadingDeg = pose.getHeading(AngleUnit.DEGREES);

            double dx = -robotX;
            double dy = -robotY;

            double fieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));

            targetTurretAngleDeg = fieldAngleDeg - robotHeadingDeg;

            while (targetTurretAngleDeg > 180) targetTurretAngleDeg -= 360;
            while (targetTurretAngleDeg < -180) targetTurretAngleDeg += 360;

            targetTurretServoPos = (targetTurretAngleDeg / 3.0) * 0.01;
            targetTurretServoPos = Math.max(0.0, Math.min(1.0, targetTurretServoPos));
        }
        telemetry.addData("RPM", top_shooter.getVelocity(AngleUnit.DEGREES) / 6);
        telemetry.addData("Target: ", target);
        telemetry.addData("AutoShoot: ", auto_shoot);
        telemetry.addData("Shooter Stable: ", shooterStable);
        telemetry.addData("Robot X (mm)", odo.getPosition().getX(DistanceUnit.MM));
        telemetry.addData("Robot Y (mm)", odo.getPosition().getY(DistanceUnit.MM));
        telemetry.addData("Robot Heading (deg)", odo.getPosition().getHeading(AngleUnit.DEGREES));
        telemetry.addData("Target Turret Angle (deg)", targetTurretAngleDeg);
        telemetry.addData("Target Turret Servo Pos", targetTurretServoPos);
        telemetry.update();
    }
}