package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.autonomous.base.BlueBaseAuto;
import org.firstinspires.ftc.teamcode.autonomous.path.BlueClosePath;

@Autonomous(name = "Blue Close Auto")
@Config
public class BlueCloseAuto extends BlueBaseAuto {
    @Override
    public void init() {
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