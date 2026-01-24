package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.autonomous.base.BlueBaseAuto;
import org.firstinspires.ftc.teamcode.autonomous.path.BlueClosePath;
import org.firstinspires.ftc.teamcode.subsystems.PinpointWrapper;

@Autonomous(name = "Blue Close Auto")
@Config
public class BlueCloseAuto extends BlueBaseAuto {
    @Override
    public void init() {
        odo = new PinpointWrapper(
                hardwareMap,
                new Pose2D(DistanceUnit.INCH, 0, 112 - 20, AngleUnit.DEGREES, 90)
        );

        super.init();
        setRobotCentricTargetInit(-55, -25);
        driveToTargetInit();

        path = BlueClosePath.build(this);
    }

    @Override
    public void loop() {
        super.loop();
        path.update();
    }
}