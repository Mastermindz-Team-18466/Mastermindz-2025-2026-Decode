package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

@TeleOp(name = "Limelight Test",  group = "Test")
public class Limelight extends OpMode {
    private Limelight3A limelight3A;

    @Override
    public void init() {
        limelight3A = hardwareMap.get(Limelight3A.class,("Lemonlight"));
        limelight3A.pipelineSwitch(0);

    }

    @Override
    public void start() {
        limelight3A.start();
    }

    @Override
    public void loop() {
        LLResult llresult = limelight3A.getLatestResult();
        if (llresult != null & llresult.isValid()){
            telemetry.addData("Target X Offset:", llresult.getTx());
            telemetry.addData("Target Y Offset:", llresult.getTy());
        }
    }
}