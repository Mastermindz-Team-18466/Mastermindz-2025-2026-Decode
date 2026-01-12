package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Flywheel {
    private final DcMotorEx topShooter;
    private final DcMotorEx bottomShooter;

    public Flywheel(HardwareMap hardwareMap) {
        topShooter = hardwareMap.get(DcMotorEx.class, "topShooter");
        bottomShooter = hardwareMap.get(DcMotorEx.class, "bottomShooter");

        topShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        bottomShooter.setDirection(DcMotorSimple.Direction.FORWARD);

        topShooter.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        bottomShooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        bottomShooter.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        bottomShooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
    }

    public double getVelocity() {
        return topShooter.getVelocity();
    }

    public void setPower(double power) {
        topShooter.setPower(power);
        bottomShooter.setPower(power);
    }
}
