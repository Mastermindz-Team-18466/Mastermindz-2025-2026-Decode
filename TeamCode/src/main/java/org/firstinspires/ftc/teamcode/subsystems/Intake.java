package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {
    private final DcMotorEx intake;

    public Intake(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    public boolean isSpinning() {
        return intake.getPower() != 0;
    }

    public void stop() {
        intake.setPower(0);
    }

    public void start() {
        intake.setPower(-1);
    }
    public void reverse() { intake.setPower(1); }
}
