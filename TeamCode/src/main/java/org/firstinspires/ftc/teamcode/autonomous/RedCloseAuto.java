package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.autonomous.base.RedBaseAuto;
import org.firstinspires.ftc.teamcode.autonomous.path.RedClosePath;
import org.firstinspires.ftc.teamcode.subsystems.PinpointWrapper;

@Autonomous(name = "Red Close Auto")
@Config
public class RedCloseAuto extends RedBaseAuto {
    @Override
    public void init() {
        odo = new PinpointWrapper(
                hardwareMap,
                new Pose2D(DistanceUnit.INCH, 0, 20, AngleUnit.DEGREES, -90)
        );

        super.init();
        setRobotCentricTargetInit(53, -25);
        driveToTargetInit();

        path = RedClosePath.build(this);
    }

    @Override
    public void loop() {
        super.loop();
        path.update();
    }
}