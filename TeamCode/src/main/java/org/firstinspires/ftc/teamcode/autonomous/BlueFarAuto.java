package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.autonomous.base.BlueBaseAuto;
import org.firstinspires.ftc.teamcode.autonomous.base.RedBaseAuto;
import org.firstinspires.ftc.teamcode.autonomous.path.BlueFarPath;
import org.firstinspires.ftc.teamcode.autonomous.path.RedFarPath;
import org.firstinspires.ftc.teamcode.subsystems.PinpointWrapper;

@Autonomous(name = "Blue Far Auto")
@Config
public class BlueFarAuto extends BlueBaseAuto {
    @Override
    public void init() {
        odo = new PinpointWrapper(
                hardwareMap,
                new Pose2D(DistanceUnit.INCH, -112, 112 - 50, AngleUnit.DEGREES, 90)
        );

        turretOffset = 2;

        flywheelTPS = 1300;

        super.init();
        setRobotCentricTargetInit(10, 3);
        driveToTargetInit();

        path = BlueFarPath.build(this);
    }

    @Override
    public void loop() {
        super.loop();
        path.update();

        hood.setPosition(0.04);
    }
}