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
                .action(a::square)
                .waitSec(3)

                .move(10, 3)

                .action(a::cross)
                .waitSec( 3)
                .action(a::circle)

                .move(20,  10)
                .move(0, 35)
                .move(0, -25)
                .waitSec(0.5)
                .move(-20, -10)
                .action(a::cross)
                .waitSec(3)
                .action(a::circle)


                .move(-3, 45)
                .waitSec(0.5)
                .move(3, -40)
                .action(a::cross)
                .waitSec(2)
                .action(a::circle)

                .move(-3, 45)
                .waitSec(0.5)
                .move(3, -40)
                .action(a::cross)
                .waitSec(2)
                .action(a::circle)

                .move(-3, 20)

                .build();
    }
}
