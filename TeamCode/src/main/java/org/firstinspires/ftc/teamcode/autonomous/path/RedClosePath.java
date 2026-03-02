package org.firstinspires.ftc.teamcode.autonomous.path;

import org.firstinspires.ftc.teamcode.autonomous.RedCloseAuto;
import org.firstinspires.ftc.teamcode.autonomous.builder.Path;
import org.firstinspires.ftc.teamcode.autonomous.builder.RedPathBuilder;

public class RedClosePath {

    public static Path build(RedCloseAuto a) {

        return new RedPathBuilder(a)
                // ===== DIAGONAL =====
                .action(a::square)
                .move(41.5, -23)
                .waitSec(0.5)
                .action(a::cross)
                .waitSec(1.2)
                .turnStraight(0.02)
                .action(a::circle)

                // ===== STRAFE TO 2ND =====
                .move(31, 8, true)
                .move(0, 40)
                .waitSec(0.5)
                .move(0, -30)
                .move(-35, -14, true)
                .waitSec(0.5)
                .action(a::cross)
                .waitSec(1.2)
                .action(a::circle)
                .turnTo180()

                // ===== STRAFE TO 2ND =====
                .move(-25, 35, true)
                .move(-22, 0)
                .carTurn(0.7)
                .waitSec(1)
                .turnStraight(0.005)
                .move(0, -10)
                .waitSec(0.5)
                .move(-30, -40)
                .waitSec(0.5)
                .action(a::cross)
                .waitSec(1.2)
                .action(a::circle)
                .turnStraight(0.02)


                // ===== STRAFE TO 3RD =====
                /*
                // ===== FORWARD =====
                .move(10, 40)
                .waitSec(0.5)
                .move(0, -37)
                .waitSec(0.5)
                .action(a::cross)
                .waitSec(1.2)
                .turnStraight()
                .action(a::circle)

                .move(54, 10, true)
                .move(0, 37)
                .action(a::triangle)
                .move(0, -20)
                .waitSec(0.5)
                .move(-55, -19)
                .waitSec(0.5)
                .action(a::cross)
                .waitSec(1.2)
                .action(a::circle)
                .turnStraight()
                */


                .action(a::square)

                //.move(30, 10)

                .build();
    }
}
