package org.firstinspires.ftc.teamcode.tuners;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.PinpointWrapper;
import org.firstinspires.ftc.teamcode.SwerveAutoPather;
import org.firstinspires.ftc.teamcode.SwerveDrivetrain;

@Autonomous(name = "TUNER: Forward / Backward Kp")
@Config
public class ForwardKpTuner extends OpMode {

    public static double DISTANCE_IN = 24;
    private SwerveDrivetrain swerve;
    private PinpointWrapper odo;
    private SwerveAutoPather auto;

    private boolean forward = true;

    @Override
    public void init() {
        swerve = new SwerveDrivetrain(hardwareMap, gamepad1, gamepad2);

        odo = new PinpointWrapper(
                hardwareMap,
                new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0)
        );

        auto = new SwerveAutoPather(swerve, odo);
    }

    @Override
    public void loop() {
        odo.updateInitDelay();
        odo.readPinpoint();

        if (auto.isFinished()) {
            auto.clear();

            if (forward) auto.forward(DISTANCE_IN);
            else auto.backward(DISTANCE_IN);

            forward = !forward;
        }

        auto.update();

        Pose2D p = odo.getRobotPos();
        telemetry.addData("X", p.getX(DistanceUnit.INCH));
        telemetry.addData("Y", p.getY(DistanceUnit.INCH));
        telemetry.addData("kP_XY", SwerveAutoPather.kP_XY);
    }
}
