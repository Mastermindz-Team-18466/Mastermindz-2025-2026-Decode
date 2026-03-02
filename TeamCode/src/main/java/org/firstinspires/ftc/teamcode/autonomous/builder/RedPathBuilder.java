package org.firstinspires.ftc.teamcode.autonomous.builder;

import org.firstinspires.ftc.teamcode.autonomous.base.RedBaseAuto;

public class RedPathBuilder {

    private final Path path = new Path();
    private final RedBaseAuto auto;

        public RedPathBuilder(RedBaseAuto auto) {
        this.auto = auto;
    }

    public RedPathBuilder move(double strafeRight, double forward) {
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

    public RedPathBuilder move(double strafeRight, double forward, boolean slowDown) {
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


    public RedPathBuilder waitSec(double seconds) {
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

    public RedPathBuilder carTurn(double seconds) {
        path.add(() -> auto.carTurn(seconds));
        return this;
    }

    public RedPathBuilder turnStraight(double kP) {
        path.add(() -> auto.turnToStraight(kP));
        return this;
    }

    public RedPathBuilder action(Runnable r) {
        path.add(() -> {
            r.run();
            return true;
        });
        return this;
    }

    public Path build() {
        return path;
    }

    public RedPathBuilder turnTo180() {
        path.add(auto::turnTo180);
        return this;
    }
}
