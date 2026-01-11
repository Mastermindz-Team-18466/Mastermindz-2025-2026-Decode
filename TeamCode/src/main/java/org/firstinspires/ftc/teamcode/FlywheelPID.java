package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;

public class FlywheelPID {
    private static final double MAX_VOLTAGE = 12.0;
    private final ElapsedTime timer = new ElapsedTime();
    private double kS;
    private double kV;
    private double kP;
    private double kD;
    private double previousError = 0.0;
    private long previousNanos = -1;

    public FlywheelPID(double kS, double kV, double kP, double kD) {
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

    /**
     * Returns power in range [0, 1], never negative
     */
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
}