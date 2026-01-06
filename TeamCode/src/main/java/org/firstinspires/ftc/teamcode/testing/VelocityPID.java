package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
@TeleOp(name = "Flywheel PIDF Test", group = "Testing")
@Config
@Disabled
public class VelocityPID extends OpMode {

    private DcMotorEx topShooter;
    private DcMotorEx bottomShooter;

    // ===== PID =====
    public static double kP = 0.0007;
    public static double kI = 0.0;
    public static double kD = 0.00005;

    // Feedforward (1 / max ticks per second)
    public static double kF = 1.0 / 2800.0;

    // Target RPM (Dashboard)
    public static double targetRPM = 0;

    private PIDController pid;

    // Encoder tracking (topShooter only)
    private int lastPos = 0;
    private long lastTime = 0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        topShooter = hardwareMap.get(DcMotorEx.class, "topShooter");
        bottomShooter = hardwareMap.get(DcMotorEx.class, "bottomShooter");

        topShooter.setDirection(DcMotorSimple.Direction.FORWARD);
        bottomShooter.setDirection(DcMotorSimple.Direction.REVERSE);

        topShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bottomShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        pid = new PIDController(kP, kI, kD);
        pid.reset();
    }

    @Override
    public void loop() {
        pid.setPID(kP, kI, kD);

        // RPM → ticks/sec
        double ticksPerRev = topShooter.getMotorType().getTicksPerRev();
        double targetVel = targetRPM * ticksPerRev / 60.0;

        double currentVel = getVelocity();
        double error = targetVel - currentVel;

        double pidOut = pid.calculate(error);
        double ffOut = kF * targetVel;

        double power = pidOut + ffOut;
        power = Math.max(-1.0, Math.min(1.0, power));

        // Master–follower
        topShooter.setPower(power);
        bottomShooter.setPower(power);

        telemetry.addData("Target RPM", targetRPM);
        telemetry.addData("Velocity (t/s)", currentVel);
        telemetry.addData("Error", error);
        telemetry.addData("Power", power);
        telemetry.update();
    }

    // Encoder velocity from topShooter
    private double getVelocity() {
        long now = System.nanoTime();
        int pos = topShooter.getCurrentPosition();

        if (lastTime == 0) {
            lastTime = now;
            lastPos = pos;
            return 0;
        }

        double dt = (now - lastTime) / 1e9;
        double velocity = (pos - lastPos) / dt;

        lastTime = now;
        lastPos = pos;

        return velocity;
    }
}
