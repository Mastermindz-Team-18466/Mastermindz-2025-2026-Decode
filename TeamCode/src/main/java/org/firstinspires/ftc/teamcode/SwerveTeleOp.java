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

@TeleOp(name = "TeleOp", group = "Concept")
@Config
public class SwerveTeleOp extends OpMode {
    private DcMotorEx top_shooter;
    private DcMotorEx bottom_shooter;
    private DcMotorEx intake;
    private DcMotorEx transfer;
    private SwerveDrivetrain swerve;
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

    // --- Auto-shoot stability tracking ---
    long shooterInRangeStartTime = 0;
    boolean shooterStable = false;
    final long STABLE_DELAY_MS = 250; // 1 second
    boolean isPreSpooled = false;

    public static double kS = 0.4;
    public static double kV = 0.0063;
    public static double kP = 0.0;
    public static double kD = 0.0;
    private FlywheelPID controller;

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

        top_shooter.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        top_shooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        bottom_shooter.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        bottom_shooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        turret_1.setPosition(0.445);
        turret_2.setPosition(0.445);

        controller = new FlywheelPID(kS, kV, kP, kD);

        swerve = new SwerveDrivetrain(hardwareMap, gamepad1, gamepad2);

        controller.reset();
    }

    @Override
    public void loop() {
        controller.updateCoefficients(kS, kV, kP, kD);

        swerve.drive();

        previousGamepad1.copy(currentGamepad1);
        currentGamepad1.copy(gamepad1);

        previousGamepad2.copy(currentGamepad2);
        currentGamepad2.copy(gamepad2);

        double measuredVel = top_shooter.getVelocity();
        double power = controller.update(target, measuredVel);

        // --- Shooter controls ---
        if (currentGamepad1.triangle && !previousGamepad1.triangle) {
            top_shooter.setPower(power);
            bottom_shooter.setPower(power);

            shooterInRangeStartTime = 0;
            shooterStable = false;
            isPreSpooled = true;
        }

        if (currentGamepad1.circle && !previousGamepad1.circle) {
            top_shooter.setPower(0);
            bottom_shooter.setPower(0);
            // auto-shoot disables automatically if shooter stops
            auto_shoot = false;
            shooterInRangeStartTime = 0;
            shooterStable = false;
            transfer.setPower(0);
            isPreSpooled = false;
        }

        if (currentGamepad1.square && !previousGamepad1.square) {
            if (intake.getPower() == -1) {
                intake.setPower(0);
            } else {
                intake.setPower(-1);
            }
        }

        if (currentGamepad1.cross && !previousGamepad1.cross) {
            if (!isPreSpooled) {
                top_shooter.setPower(power);
                bottom_shooter.setPower(power);

                shooterInRangeStartTime = 0;
                shooterStable = false;
            }

            auto_shoot = !auto_shoot;
        }

        // --- Auto-shoot logic with 1s stability ---
        if (auto_shoot) {
            if (measuredVel > target - 100 && measuredVel < target + 100) {
                // Shooter in range
                if (shooterInRangeStartTime == 0) {
                    shooterInRangeStartTime = System.currentTimeMillis();
                } else if (System.currentTimeMillis() - shooterInRangeStartTime >= STABLE_DELAY_MS) {
                    shooterStable = true;
                }
            } else {
                // Shooter out of range
                shooterInRangeStartTime = 0;
                shooterStable = false;
            }

            if (shooterStable) {
                transfer.setPower(-1);
            } else {
                transfer.setPower(0);
            }
        } else {
            transfer.setPower(0);
            shooterInRangeStartTime = 0;
            shooterStable = false;
        }

        // --- Hood controls ---
        if (currentGamepad2.dpad_up && !previousGamepad2.dpad_up) {
            hood.setPosition(hood.getPosition() + 0.01);
        }

        if (currentGamepad2.dpad_down && !previousGamepad2.dpad_down) {
            hood.setPosition(hood.getPosition() - 0.01);
        }

        if (currentGamepad2.dpad_left && !previousGamepad2.dpad_left) {
            turret_1.setPosition(turret_1.getPosition() - 0.05);
            turret_2.setPosition(turret_2.getPosition() - 0.05);
        }

        if (currentGamepad2.dpad_right && !previousGamepad2.dpad_right) {
            turret_1.setPosition(turret_1.getPosition() + 0.05);
            turret_2.setPosition(turret_2.getPosition() + 0.05);
        }

        if (currentGamepad2.left_bumper && !previousGamepad2.left_bumper) {
            turret_1.setPosition(0);
            turret_2.setPosition(0);
        }

        if (currentGamepad2.right_bumper && !previousGamepad2.right_bumper) {
            turret_1.setPosition(1);
            turret_2.setPosition(1);
        }

        // --- Target adjustments ---
        if (currentGamepad2.triangle && !previousGamepad2.triangle) target += 50;
        if (currentGamepad2.cross && !previousGamepad2.cross) target -= 50;
        if (currentGamepad2.square && !previousGamepad2.square) target -= 200;
        if (currentGamepad2.circle && !previousGamepad2.circle) target += 200;

        // --- Telemetry ---
        telemetry.addData("Velocity: ", measuredVel);
        telemetry.addData("Target: ", target);
        telemetry.addData("AutoShoot: ", auto_shoot);
        telemetry.addData("Shooter Stable: ", shooterStable);
        telemetry.addData("Turret: ", turret_1.getPosition());
        telemetry.update();
    }
}
