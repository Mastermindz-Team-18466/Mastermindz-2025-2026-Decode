package org.firstinspires.ftc.teamcode.subsystems;

import android.annotation.SuppressLint;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class RTPAxon {
    // Encoder for servo position feedback
    private final AnalogInput servoEncoder;
    // Continuous rotation servo
    private final CRServo servo;
    // Run-to-position mode flag
    private boolean rtp;
    // Current power applied to servo
    private double power;
    // Maximum allowed power
    private double maxPower;
    // Direction of servo movement
    private Direction direction;
    // Last measured angle
    private double previousAngle;
    // Accumulated rotation in degrees
    private double totalRotation;
    // Target rotation in degrees
    private double targetRotation;

    // PID controller coefficients and state
    private double kP = 0.015;
    private double kI = 0;
    private double kD = 0.0005;
    private double integralSum;
    private double lastError;
    private double maxIntegralSum;
    private double lastAngleForD = 0;
    private ElapsedTime pidTimer;
    private final double filteredAngle = 0;   // filtered encoder angle
    private double prevFilteredAngle = 0;
    private final double alphaLow = 0.3;      // low-pass smoothing factor (0-1)
    private final double alphaHigh = 0.7;     // high-pass smoothing factor (0-1)

    // Initialization and debug fields
    public double STARTPOS;
    public int ntry = 0;
    public int cliffs = 0;
    public double homeAngle;
    public double kFF = 0.12, val = 5;
    public double kalmanAngle = 0;
    public double kalmanP = 1;
    public double kalmanQ = 0.05;
    public double kalmanR = 1;
    public boolean kalmanInitalized = false;

    // Direction enum for servo
    public enum Direction {
        FORWARD,
        REVERSE
    }

    // region constructors

    // Basic constructor, defaults to FORWARD direction
    public RTPAxon(CRServo servo, AnalogInput encoder, double kFF, double val) {
        rtp = true;
        this.servo = servo;
        servoEncoder = encoder;
        this.kFF = kFF;
        this.val = val;
        direction = Direction.FORWARD;

        initialize();
    }

    // Constructor with explicit direction
    public RTPAxon(CRServo servo, AnalogInput encoder, Direction direction) {
        this.servo = servo;
        servoEncoder = encoder;
        this.direction = direction;
        initialize();
    }

    /**
     * Simple bandpass filter: combines high-pass and low-pass.
     * @param raw The raw encoder angle
     * @return filtered angle
     */

    public void setKalman(double Q, double R) {
        kalmanQ = Q;
        kalmanR = R;
    }

    private double kalmanFilter(double measuredAngle) {
        if (!kalmanInitalized) {
            kalmanAngle = measuredAngle;
            kalmanInitalized = true;
        }

        double K = kalmanP / (kalmanP + kalmanR);
        kalmanAngle = kalmanAngle + K * (measuredAngle - kalmanAngle);
        kalmanP = (1 - K) * kalmanP + kalmanQ;

        return kalmanAngle;
    }
    private double bandpassFilter(double raw) {
        // High-pass: remove slow drift
        double highPassed = alphaHigh * (prevFilteredAngle + raw - previousAngle);
        // Low-pass: smooth high-frequency noise
        double lowPassed = alphaLow * raw + (1 - alphaLow) * highPassed;

        prevFilteredAngle = lowPassed;
        return lowPassed;
    }

    // Initialization logic for servo and encoder
    private void initialize() {
        servo.setPower(0);
        try {
            Thread.sleep(50);
        } catch (InterruptedException ignored) {
        }

        // Try to get a valid starting position
        do {
            STARTPOS = getCurrentAngle();
            if (Math.abs(STARTPOS) > 1) {
                previousAngle = getCurrentAngle();
            } else {
                try {
                    Thread.sleep(50);
                } catch (InterruptedException ignored) {
                }
            }
            ntry++;
        } while (Math.abs(previousAngle) < 0.2 && (ntry < 50));

        totalRotation = 0;
        homeAngle = previousAngle;

        // Default PID coefficients
        kP = 0.015;
        kI = 0;
        kD = 0.0005;
        integralSum = 0.0;
        lastError = 0.0;
        maxIntegralSum = 100.0;
        pidTimer = new ElapsedTime();
        pidTimer.reset();

        maxPower = 0.3;
        cliffs = 0;
    }
    // endregion

    // Set servo direction
    public void setDirection(Direction direction) {
        this.direction = direction;
    }

    // Set power to servo, respecting direction and maxPower
    public void setPower(double power) {
        this.power = Math.max(-maxPower, Math.min(maxPower, power));
        servo.setPower(this.power * (direction == Direction.REVERSE ? -1 : 1));
    }

    // Get current power
    public double getPower() {
        return power;
    }

    // Set maximum allowed power
    public void setMaxPower(double maxPower) {
        this.maxPower = maxPower;
    }

    // Get maximum allowed power
    public double getMaxPower() {
        return maxPower;
    }

    // Enable or disable run-to-position mode
    public void setRtp(boolean rtp) {
        this.rtp = rtp;
        if (rtp) {
            resetPID();
        }
    }

    // Get run-to-position mode state
    public boolean getRtp() {
        return rtp;
    }

    // Set PID P coefficient
    public void setKP(double kP) {
        this.kP = kP;
    }

    // Set PID I coefficient and reset integral
    public void setKI(double kI) {
        this.kI = kI;
        resetIntegral();
    }

    // Set PID D coefficient
    public void setKD(double kD) {
        this.kD = kD;
    }

    // Set all PID coefficients
    public void setPidCoeffs(double kP, double kI, double kD){
        setKP(kP);
        setKI(kI);
        setKD(kD);
    }

    // Get PID P coefficient
    public double getKP() {
        return kP;
    }

    // Get PID I coefficient
    public double getKI() {
        return kI;
    }

    // Get PID D coefficient
    public double getKD() {
        return kD;
    }

    // Set only P coefficient (alias)
    public void setK(double k) {
        setKP(k);
    }

    // Get only P coefficient (alias)
    public double getK() {
        return getKP();
    }

    // Set maximum allowed integral sum
    public void setMaxIntegralSum(double maxIntegralSum) {
        this.maxIntegralSum = maxIntegralSum;
    }

    // Get maximum allowed integral sum
    public double getMaxIntegralSum() {
        return maxIntegralSum;
    }

    // Get total rotation since initialization
    public double getTotalRotation() {
        return totalRotation;
    }

    // Get current target rotation
    public double getTargetRotation() {
        return targetRotation;
    }

    // Increment target rotation by a value
    public void changeTargetRotation(double change) {
        targetRotation += change;
    }

    // Set target rotation and reset PID
    public void setTargetRotation(double target) {
        targetRotation = target;
        resetPID();
    }

    // Get current angle from encoder (in degrees)
    public double getCurrentAngle() {
        if (servoEncoder == null) return 0;
        double rawAngle = (servoEncoder.getVoltage() / 3.3) * (direction.equals(Direction.REVERSE) ? -360 : 360);
        double unwrapped = rawAngle;

        double delta = rawAngle - previousAngle;
        if (delta > 180) {
            unwrapped -= 360;
        } else if (delta < -180) {
            unwrapped += 360;
        }

        return kalmanFilter(unwrapped);
    }

    // Check if servo is at target (default tolerance)
    public boolean isAtTarget() {
        return isAtTarget(5);
    }

    // Check if servo is at target (custom tolerance)
    public boolean isAtTarget(double tolerance) {
        return Math.abs(targetRotation - totalRotation) < tolerance;
    }

    // Force reset total rotation and PID state
    public void forceResetTotalRotation() {
        totalRotation = 0;
        previousAngle = getCurrentAngle();
        resetPID();
    }

    // Reset PID controller state
    public void resetPID() {
        resetIntegral();
        lastError = 0;
        pidTimer.reset();
    }

    // Reset integral sum
    public void resetIntegral() {
        integralSum = 0;
    }

    // Main update loop: updates rotation, computes PID, applies power
    public synchronized void update() {
        double currentAngle = getCurrentAngle();
        double angleDifference = currentAngle - previousAngle;

        if (angleDifference > 180) {
            angleDifference -= 360;
            cliffs--;
        } else if (angleDifference < -180) {
            angleDifference += 360;
            cliffs++;
        }

        totalRotation = currentAngle - homeAngle + cliffs * 360;
        previousAngle = currentAngle;

        if (!rtp) return;

        double dt = pidTimer.seconds();
        pidTimer.reset();
        if (dt < 0.001 || dt > 1.0) return;

        double error = targetRotation - totalRotation;

        // --- Integral calculation with clamping ---
        integralSum += error * dt;
        integralSum = Math.max(-maxIntegralSum, Math.min(maxIntegralSum, integralSum));

        // Integral wind-down in deadzone
        final double INTEGRAL_DEADZONE = 2.0;
        if (Math.abs(error) < INTEGRAL_DEADZONE) {
            integralSum *= 0.95;
        }

        // Derivative
        double derivative = (currentAngle - lastAngleForD) / dt;
        lastAngleForD = currentAngle;

        lastError = error;

        // --- ERROR-SCALED P ---
        // Scale P based on error magnitude (tanh for smooth scaling)
        double scale = Math.tanh(Math.abs(error) / val); // adjust 10.0 as needed
        double effectiveP = kP * scale;

        double feedforward = kFF * scale * Math.signum(error);

        // PID output
        double pTerm = effectiveP * error;
        double iTerm = kI * integralSum;
        double dTerm = -kD * derivative;

        double output = pTerm + iTerm + dTerm + feedforward;

        servo.setPower(Math.max(-maxPower, Math.min(maxPower, output)));
    }

    // Log current state for telemetry/debug
    @SuppressLint("DefaultLocale")
    public String log() {
        return String.format(
                "Current Volts: %.3f\n" +
                        "Total Rotation: %.2f\n" +
                        "Current Power: %.3f\n" +
                        "PID Values: P=%.3f I=%.3f D=%.3f\n" +
                        "PID Terms: Error=%.2f Integral=%.2f",
                servoEncoder.getVoltage(),
                totalRotation,
                power,
                kP, kI, kD,
                targetRotation - totalRotation,
                integralSum
        );
    }
}