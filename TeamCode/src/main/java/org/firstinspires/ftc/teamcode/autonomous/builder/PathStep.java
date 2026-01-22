package org.firstinspires.ftc.teamcode.autonomous.builder;

@FunctionalInterface
public interface PathStep {
    /** @return true when this step is finished */
    boolean update();
}
