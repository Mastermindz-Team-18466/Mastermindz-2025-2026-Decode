package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autonomous.base.RedBaseAuto;
import org.firstinspires.ftc.teamcode.autonomous.path.RedFarPath;

@Autonomous(name = "Red Far Auto")
@Config
public class RedFarAuto extends RedBaseAuto {
    @Override
    public void init() {
        super.init();
        setRobotCentricTargetInit(53, -25);
        driveToTargetInit();

        path = RedFarPath.build(this);
    }

    @Override
    public void loop() {
        super.loop();
        path.update();
    }
}