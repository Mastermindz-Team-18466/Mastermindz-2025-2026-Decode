package org.firstinspires.ftc.teamcode.autonomous.builder;

import org.firstinspires.ftc.teamcode.autonomous.base.BlueBaseAuto;

public class BluePathBuilder {

    private final Path path = new Path();
    private final BlueBaseAuto auto;

    public BluePathBuilder(BlueBaseAuto auto) {
        this.auto = auto;
    }

    public BluePathBuilder move(double strafeRight, double forward) {
        path.add(() -> {
            if (!auto.started) {
                auto.setRobotCentricTarget(strafeRight, forward);
                auto.started = true;
            }

            if (auto.driveToTarget(false, false)) {
                auto.started = false;
                return true;
            }
            return false;
        });
        return this;
    }

    public BluePathBuilder move(double strafeRight, double forward, boolean slowDown) {
        path.add(() -> {
            if (!auto.started) {
                auto.setRobotCentricTarget(strafeRight, forward);
                auto.started = true;
            }

            if (auto.driveToTarget(false, true)) {
                auto.started = false;
                return true;
            }
            return false;
        });
        return this;
    }

    public BluePathBuilder waitSec(double seconds) {
        path.add(() -> {
            if (!auto.started) {
                auto.waitStartTime = auto.now();
                auto.started = true;
            }

            if (auto.now() - auto.waitStartTime >= seconds) {
                auto.started = false;
                return true;
            }
            return false;
        });
        return this;
    }

    public BluePathBuilder turnStraight(double kP) {
        path.add(() -> auto.turnToStraight(kP));
        return this;
    }

    public BluePathBuilder action(Runnable r) {
        path.add(() -> {
            r.run();
            return true;
        });
        return this;
    }

    public Path build() {
        return path;
    }
}
