package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autonomous.base.RedBaseAuto;
import org.firstinspires.ftc.teamcode.autonomous.path.RedClosePath;

@Autonomous(name = "Red Close Auto")
@Config
public class RedCloseAuto extends RedBaseAuto {
    @Override
    public void init() {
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