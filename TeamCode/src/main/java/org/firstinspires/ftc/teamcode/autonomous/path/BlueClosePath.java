package org.firstinspires.ftc.teamcode.autonomous.path;

import org.firstinspires.ftc.teamcode.autonomous.BlueCloseAuto;
import org.firstinspires.ftc.teamcode.autonomous.RedCloseAuto;
import org.firstinspires.ftc.teamcode.autonomous.builder.BluePathBuilder;
import org.firstinspires.ftc.teamcode.autonomous.builder.Path;
import org.firstinspires.ftc.teamcode.autonomous.builder.RedPathBuilder;

public class BlueClosePath {

    public static Path build(BlueCloseAuto a) {

        return new BluePathBuilder(a)

                // ===== DIAGONAL =====
                .action(a::triangle)
                .action(a::square)
                .move(-41, -23, true)
                .action(a::cross)

                // ===== WAIT + SHOOT =====
                .turnStraight(0.02)
                .waitSec(1.2)
                .action(a::circle)

                // ===== FORWARD =====
                .move(-10, 44)
                .waitSec(1.5)
                .action(a::triangle)

                // ===== BACKWARD =====
                .move(0, -30)
                .action(a::cross)

                // ===== WAIT + SHOOT =====
                .waitSec(1.2)
                .action(a::circle)
                .turnStraight(0.02)

                // ===== STRAFE TO 2ND =====
                .move(-33, 3, true)
                .move(0, 41)
                .waitSec(0.5)
                .action(a::triangle)

                // ===== BACK =====
                .move(0, -20)
                .waitSec(0.5)
                .move(35, -24, true)
                .action(a::cross)

                // ===== WAIT + SHOOT =====
                .waitSec(1.2)
                .action(a::circle)
                .turnStraight(0.02)

                // ===== STRAFE TO 3RD =====
                .move(-60, 10, true)
                .move(0, 40)
                .action(a::triangle)
                .move(0, -20, true)
                .move(55, -19, true)
                .waitSec(0.5)
                .action(a::cross)

                // ===== FINAL WAIT =====
                .waitSec(1.2)
                .action(a::circle)
                .turnStraight(0.02)

                // ===== DONE =====
                .action(a::square)

                .move(-30, 10, true)

                .build();
    }
}
