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
                .move(53, -23)
                .action(a::cross)

                // ===== WAIT + SHOOT =====
                .turnStraight()
                .waitSec(2.5)
                .action(a::circle)

                // ===== FORWARD =====
                .move(0, 40, true)
                .waitSec(0.5)
                .action(a::triangle)

                // ===== BACKWARD =====
                .move(0, -40)
                .action(a::cross)

                // ===== WAIT + SHOOT =====
                .waitSec(2.5)
                .action(a::circle)
                .turnStraight()

                // ===== STRAFE TO 2ND =====
                .move(24, 0, true)
                .waitSec(0.5)
                .move(0, 44, true)
                .waitSec(0.5)
                .action(a::triangle)

                // ===== BACK =====
                .move(0, -20)
                .waitSec(0.5)
                .move(-28, -24)
                .action(a::cross)

                // ===== WAIT + SHOOT =====
                .waitSec(2.5)
                .action(a::circle)
                .turnStraight()

                // ===== STRAFE TO 3RD =====
                .move(55, 0, true)
                .waitSec(0.5)
                .move(0, 39, true)
                .action(a::triangle)
                .waitSec(0.5)
                .move(-55, -39)
                .action(a::cross)

                // ===== FINAL WAIT =====
                .waitSec(2.5)
                .action(a::circle)
                .turnStraight()

                // ===== DONE =====
                .action(a::square)

                .build();
    }
}
