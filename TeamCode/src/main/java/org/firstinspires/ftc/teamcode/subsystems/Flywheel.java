package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class Flywheel {
    private final DcMotorEx topShooter;
    private final DcMotorEx bottomShooter;
    private boolean shouldBeSpinning = false;
    private static final double MAX_VOLTAGE = 10.0;
    private final ElapsedTime timer = new ElapsedTime();
    private double kS;
    private double kV;
    private double kP;
    private double kD;
    private double previousError = 0.0;
    private long previousNanos = -1;
    private long inRangeStartTime = 0;
    private double targetVelocity = 0;
    double lastVelocity = 0;
    public boolean isPreSpooling = false;

    public Flywheel(HardwareMap hardwareMap, double kS, double kV, double kP, double kD) {
        topShooter = hardwareMap.get(DcMotorEx.class, "topShooter");
        bottomShooter = hardwareMap.get(DcMotorEx.class, "bottomShooter");

        topShooter.setDirection(DcMotorSimple.Direction.FORWARD);
        bottomShooter.setDirection(DcMotorSimple.Direction.REVERSE);

        topShooter.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        bottomShooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        bottomShooter.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        bottomShooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        this.kS = kS;
        this.kV = kV;
        this.kP = kP;
        this.kD = kD;
    }

    public void updateCoefficients(double kS, double kV, double kP, double kD) {
        this.kS = kS;
        this.kV = kV;
        this.kP = kP;
        this.kD = kD;
    }

    public double update(double targetVel, double measuredVel) {

        long nanos = timer.nanoseconds();

        // --- Compute dt in seconds ---
        double dt;
        if (previousNanos < 0) {
            dt = 0;
        } else {
            dt = (nanos - previousNanos) * 1e-9;
            dt = Math.max(dt, 1e-6); // prevent divide-by-zero
        }

        // --- Feedforward ---
        double ff = 0;
        if (Math.abs(targetVel) > 1e-3)
            ff += kS * Math.signum(targetVel);
        ff += kV * targetVel;

        // --- PD feedback ---
        double error = targetVel - measuredVel;
        double derivative = (error - previousError) / dt;

        double feedback = kP * error + kD * derivative;

        // --- Sum and clamp ---
        double volts = ff + feedback;
        volts = Math.max(0.0, Math.min(MAX_VOLTAGE, volts));

        // --- update state ---
        previousError = error;
        previousNanos = nanos;

        // output as 0..1 power
        return volts / MAX_VOLTAGE;
    }

    public void reset() {
        previousError = 0.0;
        previousNanos = timer.nanoseconds();
    }

    public double getVelocity() { return -topShooter.getVelocity(); }

    public void setPower(double power) {
        topShooter.setPower(power);
        bottomShooter.setPower(power);
    }

    public void stop() {
        topShooter.setPower(0);
        bottomShooter.setPower(0);
        shouldBeSpinning = false;
        inRangeStartTime = 0;
    }

    public void initiateSpinning(boolean preSpooling) {
        if (!shouldBeSpinning) {
            inRangeStartTime = System.currentTimeMillis();
        }

        shouldBeSpinning = true;

        isPreSpooling = preSpooling;
    }

    public boolean shouldBeSpinning() {
        return shouldBeSpinning;
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public void setTargetVelocity(double targetVelocity) {
        this.targetVelocity = targetVelocity;
    }

    public void changeTargetVelocityBy(double deltaVelocity) {
        this.targetVelocity += deltaVelocity;
    }

    public void resetStabilityTimer() {
        inRangeStartTime = System.currentTimeMillis();
    }
    public boolean isReadyToShootAuto() {
        double error = Math.abs(getVelocity() - targetVelocity);
        double accel = Math.abs(getVelocity() - lastVelocity);

        lastVelocity = getVelocity();

        return error < 80 && accel < 20;
    }

    public boolean isReadyToShoot() {
        double error = Math.abs(getVelocity() - targetVelocity);
        double accel = Math.abs(getVelocity() - lastVelocity);

        lastVelocity = getVelocity();

        return error < 80 && accel < 50;
    }

    public boolean isReadyToShoot(double tps) {
        double error = Math.abs(getVelocity() - tps);
        double accel = Math.abs(getVelocity() - lastVelocity);

        lastVelocity = getVelocity();

        return error < 80 && accel < 50;
    }

    public boolean isReadyToShootSlow(double tps) {
        double error = Math.abs(getVelocity() - tps);
        double accel = Math.abs(getVelocity() - lastVelocity);

        lastVelocity = getVelocity();

        return error < 150;
    }

    public double getCurrent(CurrentUnit currentUnit) {
        return topShooter.getCurrent(CurrentUnit.AMPS);
    }
}
