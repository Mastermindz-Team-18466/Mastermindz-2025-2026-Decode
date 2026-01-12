package org.firstinspires.ftc.teamcode.testing;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.SwerveDrivetrain;

@Config
@TeleOp(name="goBILDA Pinpoint Example", group="Linear OpMode")
@Disabled
public class SensorGoBildaPinpointExample extends LinearOpMode {

    GoBildaPinpointDriver odo;
    private Servo turret_1;
    private Servo turret_2;

    double oldTime = 0;
    public static double tpos = 0.445;

    double[] f = new double[2];
    double[] g = new double[2];

    double xMult = 60 / 40.1689;
    double yMult = 60 / 40.3;

    private SwerveDrivetrain swerve;

    @Override
    public void runOpMode() {

        turret_1 = hardwareMap.get(Servo.class, "turretLeft");
        turret_2 = hardwareMap.get(Servo.class, "turretRight");

        swerve = new SwerveDrivetrain(hardwareMap, gamepad1, gamepad2);

        // Turret linear mappings
        f[0] = -0.00311963;
        f[1] = 0.44042;
        g[0] = -0.00311963;
        g[1] = 1.56;

        odo = hardwareMap.get(GoBildaPinpointDriver.class, "pin");
        odo.setOffsets(0, 0, DistanceUnit.INCH);
        odo.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );
        odo.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
        odo.resetPosAndIMU();

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        resetRuntime();

        while (opModeIsActive()) {

            swerve.drive();
            odo.update();

            Pose2D pos = odo.getPosition();

            // -------------------------------
            // ROBOT POSE
            // -------------------------------
            double robotX = pos.getX(DistanceUnit.INCH) * xMult;
            double robotY = pos.getY(DistanceUnit.INCH) * yMult;

            double robotHeading = -pos.getHeading(AngleUnit.DEGREES);

            double targetX = 0.0;
            double targetY = 20.0;

            // Vector to target
            double dx = targetX - robotX;
            double dy = targetY - robotY;

            // Field-centric angle to target
            double targetAngle = Math.toDegrees(Math.atan2(dy, dx));

            double turretAngle = 90 - targetAngle + (180 - robotHeading);

            while (turretAngle < 0) turretAngle += 360;
            while (turretAngle >= 360) turretAngle -= 360;

            // -------------------------------
            // SERVO MAPPING
            // -------------------------------
            if (turretAngle < 141.177) {
                tpos = f[0] * turretAngle + f[1];
            } else {
                tpos = g[0] * turretAngle + g[1];
            }

            tpos = Math.max(0, Math.min(1, tpos));

            turret_1.setPosition(tpos);
            turret_2.setPosition(tpos);

            // -------------------------------
            // TELEMETRY
            // -------------------------------
            telemetry.addData("Robot X", robotX);
            telemetry.addData("Robot Y", robotY);
            telemetry.addData("Robot Heading", robotHeading);
            telemetry.addData("Target Angle", targetAngle);
            telemetry.addData("Turret Angle", turretAngle);
            telemetry.addData("Turret Servo Pos", tpos);
            telemetry.update();
        }
    }
}