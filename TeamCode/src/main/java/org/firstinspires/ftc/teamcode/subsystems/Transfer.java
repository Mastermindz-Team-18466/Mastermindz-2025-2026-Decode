package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Transfer {
    private final DcMotorEx transfer;
    private double stopSpeed = 0;

    public Transfer(HardwareMap hardwareMap) {
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    public Transfer(HardwareMap hardwareMap, double stopSpeed) {
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        this.stopSpeed = stopSpeed;
    }

    public void stop(double speed) {
        transfer.setPower(speed);
    }
    public void stop() {
        transfer.setPower(-0.1);
    }
    public void start() {
        transfer.setPower(-1);
    }
    public void reverse() {transfer.setPower(1);}
}
