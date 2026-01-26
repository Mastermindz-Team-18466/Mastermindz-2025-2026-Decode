package org.firstinspires.ftc.teamcode.autonomous.path;

import org.firstinspires.ftc.teamcode.autonomous.RedCloseAuto;
import org.firstinspires.ftc.teamcode.autonomous.RedFarAuto;
import org.firstinspires.ftc.teamcode. autonomous.builder.Path;
import org.firstinspires.ftc.teamcode.autonomous.builder.RedPathBuilder;

public class RedFarPath {

    public static Path build(RedFarAuto a) {

        return new RedPathBuilder(a)
                .action(a::square)
                .action(a::triangle)

                .move(-10, 3, true)

                .action(a::cross)
                .waitSec(3)
                .action(a::circle)
                .turnStraight()

                .move(3, 43)
                .turnStraight()
                .waitSec(1.5)
                .move(0, -25)

                .action(a::cross)
                .waitSec(3)
                .action(a::circle)
                .turnStraight()

                .move(3, 42)
                .turnStraight()
                .waitSec(1.5)
                .move(0, -25)

                .action(a::cross)
                .waitSec(3)
                .action(a::circle)
                .turnStraight()

                .move(3, 20)

                .build();
    }
}
