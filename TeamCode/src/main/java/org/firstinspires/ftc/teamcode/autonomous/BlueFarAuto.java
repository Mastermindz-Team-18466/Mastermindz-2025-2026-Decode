package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autonomous.base.BlueBaseAuto;
import org.firstinspires.ftc.teamcode.autonomous.path.BlueClosePath;
import org.firstinspires.ftc.teamcode.autonomous.path.BlueFarPath;

@Autonomous(name = "Blue Far Auto")
@Config
public class BlueFarAuto extends BlueBaseAuto {
    @Override
    public void init() {
        super.init();
        setRobotCentricTargetInit(-55, -25);
        driveToTargetInit();

        path = BlueFarPath.build(this);
    }

    @Override
    public void loop() {
        super.loop();
        path.update();
    }
}