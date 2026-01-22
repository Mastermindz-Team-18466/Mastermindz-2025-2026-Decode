package org.firstinspires.ftc.teamcode.autonomous.path;

import org.firstinspires.ftc.teamcode.autonomous.BlueCloseAuto;
import org.firstinspires.ftc.teamcode.autonomous.builder.BluePathBuilder;
import org.firstinspires.ftc.teamcode.autonomous.builder.Path;

public class BlueClosePath {

    public static Path build(BlueCloseAuto a) {

        return new BluePathBuilder(a)
                .action(() -> a.overrideTransfer = true)

                // ===== DIAGONAL =====
                .action(a::triangle)
                .action(a::square)
                .move(-55, -25)
                .action(a::cross)

                // ===== WAIT + SHOOT =====
                .turnStraight()
                .waitSec(2.5)
                .action(() -> a.overrideTransfer = true)
                .waitSec(0.5)
                .action(a::circle)

                // ===== FORWARD =====
                .move(0, 45)
                .waitSec(0.5)
                .action(a::triangle)

                // ===== BACKWARD =====
                .move(0, -45)
                .action(a::cross)

                // ===== WAIT + SHOOT =====
                .turnStraight()
                .waitSec(2.5)
                .action(() -> a.overrideTransfer = true)
                .waitSec(0.5)
                .action(a::circle)

                // ===== STRAFE TO 2ND =====
                .move(-30, 0)
                .move(0, 42)
                .waitSec(0.5)
                .action(a::triangle)

                // ===== BACK =====
                .move(0, -20)
                .move(35, -30)
                .action(a::cross)

                // ===== WAIT + SHOOT =====
                .turnStraight()
                .waitSec(2.5)
                .action(() -> a.overrideTransfer = true)
                .waitSec(0.5)
                .action(a::circle)

                // ===== STRAFE TO 3RD =====
                .move(-57, 0)
                .move(0, 39)
                .action(a::triangle)
                .move(57, -39)
                .action(a::cross)

                // ===== FINAL WAIT =====
                .turnStraight()
                .waitSec(3.0)

                // ===== DONE =====
                .action(a::square)

                .build();
    }
}