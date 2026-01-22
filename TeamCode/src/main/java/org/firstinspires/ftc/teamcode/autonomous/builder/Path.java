package org.firstinspires.ftc.teamcode.autonomous.builder;

import java.util.ArrayList;
import java.util.List;

public class Path {

    private final List<PathStep> steps = new ArrayList<>();
    private int index = 0;

    public Path add(PathStep step) {
        steps.add(step);
        return this;
    }

    public void update() {
        if (index >= steps.size()) return;

        if (steps.get(index).update()) {
            index++;
        }
    }

    public boolean isFinished() {
        return index >= steps.size();
    }

    public int getIndex() {
        return index;
    }
}
