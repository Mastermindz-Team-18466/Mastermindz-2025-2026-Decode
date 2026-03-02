package org.firstinspires.ftc.teamcode.subsystems;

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
        turretLeft.setPosition(clamp(p, 0.1, 0.9));
        turretRight.setPosition(clamp(p, 0.1, 0.9));
        position = turretLeft.getPosition();
    }

    public void changePositionBy(double p) {
        turretLeft.setPosition(clamp(turretLeft.getPosition() + p, 0.1, 0.9));
        turretRight.setPosition(clamp(turretRight.getPosition() + p, 0.1, 0.9));
        position = turretLeft.getPosition();
    }

    public double calculateTargetAngleRed(double robotX, double robotY, double robotHeading, Pose2D robotVelocity) {
        double dx = -robotX;
        double dy = -robotY;

        double distance = Math.hypot(dx, dy);

        double time = 0.1;

        double vx = robotVelocity.getX(DistanceUnit.INCH);
        double vy = robotVelocity.getY(DistanceUnit.INCH);

        double compensatedX = dx - vx * time;
        double compensatedY = dy - vy * time;

        double fieldAngleDeg = Math.toDegrees(Math.atan2(compensatedY, compensatedX));

        double targetTurretAngle = fieldAngleDeg - robotHeading;

        while (targetTurretAngle > 180) targetTurretAngle -= 360;
        while (targetTurretAngle < -180) targetTurretAngle += 360;

        return targetTurretAngle;
    }

    public double calculateTargetAngleBlue(double robotX, double robotY, double robotHeading, Pose2D robotVelocity) {
        double dx = -robotX;
        double dy = 112 - robotY;

        double distance = Math.hypot(dx, dy);

        double time = 0.1;

        double vx = robotVelocity.getX(DistanceUnit.INCH);
        double vy = robotVelocity.getY(DistanceUnit.INCH);

        double compensatedX = dx - vx * time;
        double compensatedY = dy - vy * time;

        double fieldAngleDeg = Math.toDegrees(Math.atan2(compensatedY, compensatedX));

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
