package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Hood {
    private final Servo hood;
    private double position = 0.25;

    public Hood(HardwareMap hardwareMap) {
        hood = hardwareMap.get(Servo.class, "hood");
        hood.setPosition(0.25);
    }

    public double getPosition() {
        return position;
    }

    private double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }

    public void setPosition(double p) {
        hood.setPosition(clamp(p, 0.25, 0.6));
        position = clamp(p, 0.25, 0.6);
    }

    public void changePositionBy(double p) {
        hood.setPosition(clamp(hood.getPosition() + p, 0.25, 0.6));
    }
}
