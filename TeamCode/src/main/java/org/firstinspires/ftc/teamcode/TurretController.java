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
            position = clamp(position, 0.05, 0.95);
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
        turretLeft.setPosition(clamp(p, 0.05, 0.95));
        turretRight.setPosition(clamp(p, 0.05, 0.95));
        position = turretLeft.getPosition();
    }

    public void changePositionBy(double p) {
        turretLeft.setPosition(clamp(turretLeft.getPosition() + p, 0.05, 0.95));
        turretRight.setPosition(clamp(turretRight.getPosition() + p, 0.05, 0.95));
        position = turretLeft.getPosition();
    }

    public double calculateTargetAngleRed(double robotX, double robotY, double robotHeading) {
        double dx = -robotX;
        double dy = -robotY;

        double fieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));

        double targetTurretAngle = fieldAngleDeg - robotHeading;

        while (targetTurretAngle > 180) targetTurretAngle -= 360;
        while (targetTurretAngle < -180) targetTurretAngle += 360;

        return targetTurretAngle;
    }

    public double calculateTargetAngleBlue(double robotX, double robotY, double robotHeading) {
        double dx = -robotX;
        double dy = 144 - robotY;

        double fieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));

        double targetTurretAngle = fieldAngleDeg - robotHeading;

        while (targetTurretAngle > 180) targetTurretAngle -= 360;
        while (targetTurretAngle < -180) targetTurretAngle += 360;

        return targetTurretAngle;
    }

    public double positionFromAngle(double angle) {
        if (angle < 141.177) {
            return -0.00311963 * angle + 0.44042;
        } else {
            return -0.00311963 * angle + 1.56;
        }
    }

    public void holdPosition() {
        turretLeft.setPosition(turretLeft.getPosition());
        turretRight.setPosition(turretRight.getPosition());
    }
}
