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
                .action(a::triangle)

                .move(10, 3, true)

                .action(a::cross)
                .waitSec(3)
                .action(a::circle)
                .turnStraight()

                .move(27.5, 5, true)
                .move(0, 39)
                .waitSec(1.5)
                .move(-20, -40, true)

                .action(a::cross)

                // ===== WAIT + SHOOT =====
                .waitSec(3)
                .action(a::circle)
                .turnStraight()

                .move(-12, 38)
                .move(10, -20)
                .move(-7, 25)
                .move(7, -37)

                .action(a::cross)
                .waitSec(3)
                .action(a::circle)
                .turnStraight()

                .move(10, 20)

                .build();
    }
}
