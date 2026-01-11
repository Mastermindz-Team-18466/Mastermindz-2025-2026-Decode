package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.FlywheelPID;

@Config
@TeleOp(name = "Flywheel PID Tuner", group = "Tuning")
public class FlywheelPIDTuner extends LinearOpMode {

    public static double TARGET_VELOCITY = 1500; // ticks/sec
    public static double kS = 0.0;
    public static double kV = 0.0;
    public static double kP = 0.0;
    public static double kD = 0.0;

    private DcMotorEx top_shooter;
    private DcMotorEx bottom_shooter;
    private FlywheelPID controller;

    @Override
    public void runOpMode() {
        top_shooter = hardwareMap.get(DcMotorEx.class, "topShooter");
        bottom_shooter = hardwareMap.get(DcMotorEx.class, "bottomShooter");

        top_shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        bottom_shooter.setDirection(DcMotorSimple.Direction.REVERSE);

        top_shooter.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        top_shooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        bottom_shooter.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        bottom_shooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        controller = new FlywheelPID(kS, kV, kP, kD);

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        waitForStart();
        controller.reset();

        while (opModeIsActive()) {

            controller.updateCoefficients(kS, kV, kP, kD);

            double measuredVel = top_shooter.getVelocity();
            double power = controller.update(TARGET_VELOCITY, measuredVel);
            double current = top_shooter.getCurrent(CurrentUnit.AMPS);

            top_shooter.setPower(power);
            bottom_shooter.setPower(power);

            telemetry.addData("Target Velocity", TARGET_VELOCITY);
            telemetry.addData("Measured Velocity", measuredVel);
            telemetry.addData("Error", TARGET_VELOCITY - measuredVel);
            telemetry.addData("Motor Power", power);
            telemetry.addData("Current (A)", current);

            telemetry.addData("kS", kS);
            telemetry.addData("kV", kV);
            telemetry.addData("kP", kP);
            telemetry.addData("kD", kD);

            telemetry.update();
        }

        top_shooter.setPower(0);
        bottom_shooter.setPower(0);
    }
}