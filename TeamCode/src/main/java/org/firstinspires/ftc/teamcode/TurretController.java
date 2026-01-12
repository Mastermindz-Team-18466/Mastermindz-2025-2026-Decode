package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class TurretController {
    private final Servo turretLeft;
    private final Servo turretRight;
    private double position;
    private final double kP;
    private final double deadzone;

    public TurretController(double startPos, double kP, double deadzone, HardwareMap hardwareMap) {
        turretLeft = hardwareMap.get(Servo.class, "turretLeft");
        turretRight = hardwareMap.get(Servo.class, "turretRight");
        this.position = startPos;
        this.kP = kP;
        this.deadzone = deadzone;

        turretLeft.setPosition(position);
        turretRight.setPosition(position);
    }

    public void updateFromTx(double tx) {
        if (Math.abs(tx) > deadzone) {
            position += kP * tx;
            position = clamp(position, 0, 1);
            turretLeft.setPosition(position);
            turretRight.setPosition(position);
        }
    }

    public double getPosition() {
        return position;
    }

    private double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }

    public void setPosition(double p) {
        turretLeft.setPosition(clamp(p, 0, 1));
        turretRight.setPosition(clamp(p, 0, 1));
        position = clamp(p, 0, 1);
    }

    public double calculateRoughPositionFromOdometry(double robotX, double robotY, double robotHeading) {
        double dx = -robotX;
        double dy = -robotY;

        double fieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));

        double targetTurretAngle = fieldAngleDeg - robotHeading;

        while (targetTurretAngle > 180) targetTurretAngle -= 360;
        while (targetTurretAngle < -180) targetTurretAngle += 360;

        double position = 0;

        if (targetTurretAngle < 141.177) {
            position = -0.00311963 * targetTurretAngle + 0.44042;
        } else {
            position = -0.00311963 * targetTurretAngle + 1.56;
        }

        return position;
    }
}
