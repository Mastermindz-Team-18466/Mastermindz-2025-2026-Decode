package org.firstinspires.ftc.teamcode.tuners;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;

@Config
@TeleOp(name = "Flywheel PID Tuner", group = "Tuning")
@Disabled
public class FlywheelPIDTuner extends LinearOpMode {

    public static double TARGET_VELOCITY = 1500; // ticks/sec
    public static double kS = 0.0;
    public static double kV = 0.0;
    public static double kP = 0.0;
    public static double kD = 0.0;
    private Flywheel flywheel;

    @Override
    public void runOpMode() {
        flywheel = new Flywheel(hardwareMap, kS, kV, kP, kD);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        waitForStart();
        flywheel.reset();

        while (opModeIsActive()) {

            flywheel.updateCoefficients(kS, kV, kP, kD);

            double measuredVel = flywheel.getVelocity();
            double power = flywheel.update(TARGET_VELOCITY, measuredVel);
            double current = flywheel.getCurrent(CurrentUnit.AMPS);

            flywheel.setPower(power);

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

        flywheel.setPower(0);
    }
}