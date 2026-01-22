package org.firstinspires.ftc.teamcode.autonomous.path;

import org.firstinspires.ftc.teamcode.autonomous.RedCloseAuto;
import org.firstinspires.ftc.teamcode.autonomous.RedFarAuto;
import org.firstinspires.ftc.teamcode.autonomous.builder.Path;
import org.firstinspires.ftc.teamcode.autonomous.builder.RedPathBuilder;

public class RedFarPath {

    public static Path build(RedFarAuto a) {

        return new RedPathBuilder(a)
                .action(a::square)
                .action(a::triangle)


                .build();
    }
}
