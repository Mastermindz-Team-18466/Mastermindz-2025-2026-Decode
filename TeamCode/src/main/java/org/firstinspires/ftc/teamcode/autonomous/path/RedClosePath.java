package org.firstinspires.ftc.teamcode.autonomous.path;

import org.firstinspires.ftc.teamcode.autonomous.RedCloseAuto;
import org.firstinspires.ftc.teamcode.autonomous.builder.Path;
import org.firstinspires.ftc.teamcode.autonomous.builder.RedPathBuilder;

public class RedClosePath {

    public static Path build(RedCloseAuto a) {

        return new RedPathBuilder(a)

                // ===== DIAGONAL =====
                .action(a::triangle)
                .action(a::square)
                .move(41.5, -23, true)
                .action(a::cross)

                // ===== WAIT + SHOOT =====
                .turnStraight()
                .waitSec(1.2)
                .action(a::circle)

                // ===== FORWARD =====
                .move(10, 42)
                .waitSec(1.5)
                .action(a::triangle)

                // ===== BACKWARD =====
                .move(0, -37)
                .action(a::cross)

                // ===== WAIT + SHOOT =====
                .waitSec(1.2)
                .action(a::circle)
                .turnStraight()

                // ===== STRAFE TO 2ND =====
                .move(28, 8, true)
                .move(0, 41)
                .waitSec(0.5)
                .action(a::triangle)

                // ===== BACK =====
                .move(0, -20)
                .waitSec(0.5)
                .move(-28, -24, true)
                .action(a::cross)

                // ===== WAIT + SHOOT =====
                .waitSec(1.2)
                .action(a::circle)
                .turnStraight()

                // ===== STRAFE TO 3RD =====
                .move(54, 10, true)
                .move(0, 37)
                .action(a::triangle)
                .move(0, -20, true)
                .move(-55, -19, true)
                .waitSec(0.5)
                .action(a::cross)

                // ===== FINAL WAIT =====
                .waitSec(1.2)
                .action(a::circle)
                .turnStraight()

                // ===== DONE =====
                .action(a::square)

                .move(30, 10, true)

                .build();
    }
}
