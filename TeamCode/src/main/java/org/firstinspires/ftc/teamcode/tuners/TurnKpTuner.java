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

@Autonomous(name = "TUNER: Turn Kp")
@Config
public class TurnKpTuner extends OpMode {

    public static double TURN_DEG = 90;

    private SwerveDrivetrain swerve;
    private PinpointWrapper odo;
    private SwerveAutoPather auto;

    private boolean clockwise = true;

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

            double heading = odo.getRobotPos().getHeading(AngleUnit.DEGREES);
            auto.turnTo(clockwise ? heading + TURN_DEG : heading - TURN_DEG);

            clockwise = !clockwise;
        }

        auto.update();

        telemetry.addData("Heading", odo.getRobotPos().getHeading(AngleUnit.DEGREES));
        telemetry.addData("kP_HEADING", SwerveAutoPather.kP_HEADING);
    }
}
