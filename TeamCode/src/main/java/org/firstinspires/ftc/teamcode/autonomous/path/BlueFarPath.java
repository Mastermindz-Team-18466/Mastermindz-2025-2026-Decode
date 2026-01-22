package org.firstinspires.ftc.teamcode.autonomous.path;

import org.firstinspires.ftc.teamcode.autonomous.BlueFarAuto;
import org.firstinspires.ftc.teamcode.autonomous.RedCloseAuto;
import org.firstinspires.ftc.teamcode.autonomous.RedFarAuto;
import org.firstinspires.ftc.teamcode.autonomous.builder.BluePathBuilder;
import org.firstinspires.ftc.teamcode.autonomous.builder.Path;
import org.firstinspires.ftc.teamcode.autonomous.builder.RedPathBuilder;

public class BlueFarPath {

    public static Path build(BlueFarAuto a) {

        return new BluePathBuilder(a)
                .build();
    }
}
