package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "ShooterTest", group = "Concept")
@Config
public class Shooter extends OpMode {
    private DcMotorEx top_shooter;
    private DcMotorEx bottom_shooter;
    private DcMotorEx intake;
    private DcMotorEx transfer;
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

        turret_1.setPosition(1);
        turret_2.setPosition(1);
        hood.setPosition(hood_start);

        top_shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bottom_shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    @Override
    public void loop() {
        previousGamepad1.copy(currentGamepad1);
        currentGamepad1.copy(gamepad1);

        previousGamepad2.copy(currentGamepad2);
        currentGamepad2.copy(gamepad2);

        if (currentGamepad1.triangle && !previousGamepad1.triangle) {
            double tps = target * top_shooter.getMotorType().getTicksPerRev() / 60.0;
            top_shooter.setVelocity(-tps);
            bottom_shooter.setVelocity(-tps);
        }

        if (currentGamepad1.square && !previousGamepad1.square) {
            if (intake.getPower() == 1) {
                intake.setPower(0);
            } else {
                intake.setPower(1);
            }
        }

        if (currentGamepad1.circle && !previousGamepad1.circle) {
            auto_shoot = !auto_shoot;
        }

        if (auto_shoot) {
            if ((top_shooter.getVelocity(AngleUnit.DEGREES) / 6 + 1) > -target && (top_shooter.getVelocity(AngleUnit.DEGREES) / 6 - 1) < -target) {
                transfer.setPower(-1);
            } else {
                transfer.setPower(0);
            }
        }

        if (currentGamepad1.dpad_left && !previousGamepad1.dpad_left) {
            turret_1.setPosition(turret_1.getPosition() - 0.01);
            turret_2.setPosition(turret_2.getPosition() - 0.01);
        }

        if (currentGamepad1.dpad_right && !previousGamepad1.dpad_right) {
            turret_1.setPosition(turret_1.getPosition() + 0.01);
            turret_2.setPosition(turret_2.getPosition() + 0.01);
        }

        if (currentGamepad1.dpad_up && !previousGamepad1.dpad_up) {
            hood.setPosition(hood.getPosition() + 0.01);
        }

        if (currentGamepad1.dpad_down && !previousGamepad1.dpad_down) {
            hood.setPosition(hood.getPosition() - 0.01);
        }

        if (currentGamepad2.dpad_up && !previousGamepad2.dpad_up) {
            target += 1;
        }

        if (currentGamepad2.dpad_down && !previousGamepad2.dpad_down) {
            target -= 1;
        }

        if (currentGamepad2.dpad_left && !previousGamepad2.dpad_left) {
            target -= 10;
        }

        if (currentGamepad2.dpad_right && !previousGamepad2.dpad_right) {
            target += 10;
        }

        telemetry.addData("RPM: ", top_shooter.getVelocity(AngleUnit.DEGREES) / 6);
        telemetry.addData("Target: ", target);
        telemetry.update();
    }
}