package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

@Config
public class PinpointWrapper {
    public static double xOffset = -188;
    public static double yOffset = -188;
    private final GoBildaPinpointDriver pinpoint;
    private final ElapsedTime initTimer = new ElapsedTime();
    private boolean poseInitialized = false;
    private boolean waitingToSetPose = false;
    private Pose2D startPose;
    private Pose2D robotPos;
    private Pose2D robotVelocity;

    public PinpointWrapper(HardwareMap hardwareMap, Pose2D startPose) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pin");

        configurePinpoint(xOffset, yOffset, DistanceUnit.MM);

        this.startPose = startPose;
        pinpoint.resetPosAndIMU();

        initTimer.reset();
        waitingToSetPose = true;
    }

    public PinpointWrapper(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pin");

        configurePinpoint(xOffset, yOffset, DistanceUnit.MM);

        pinpoint.recalibrateIMU();
    }

    public void recalibrateIMU() {
        pinpoint.recalibrateIMU();
    }

    public void updateInitDelay() {
        if (waitingToSetPose && initTimer.milliseconds() >= 500) {
            setPosition(startPose);
            waitingToSetPose = false;
            poseInitialized = true;
        }
    }

    public Pose2D getStartPose() {
        return startPose;
    }

    public void setPosition(Pose2D position) {
        pinpoint.setPosX(position.getX(DistanceUnit.INCH), DistanceUnit.INCH);
        pinpoint.setPosY(position.getY(DistanceUnit.INCH), DistanceUnit.INCH);
        pinpoint.setHeading(position.getHeading(AngleUnit.DEGREES), AngleUnit.DEGREES);

    }

    public void setPositionTranslational(Pose2D position) {
        pinpoint.setPosX(position.getX(DistanceUnit.INCH), DistanceUnit.INCH);
        pinpoint.setPosY(position.getY(DistanceUnit.INCH), DistanceUnit.INCH);

    }

    private void configurePinpoint(double xOffset, double yOffset, DistanceUnit units) {
        pinpoint.setOffsets(xOffset, yOffset, units);

        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);

        //pinpoint.resetPosAndIMU();
    }

    public void readPinpoint() {
        pinpoint.update();
        robotPos = new Pose2D(DistanceUnit.INCH, pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH), AngleUnit.DEGREES, pinpoint.getHeading(AngleUnit.DEGREES));
        robotVelocity = new Pose2D(DistanceUnit.INCH, pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH), AngleUnit.DEGREES, pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
    }

    public Pose2D getRobotPos() {
        return robotPos;
    }

    public Pose2D getRobotVelocity() {
        return robotVelocity;
    }

    public boolean isPoseInitialized() {
        return poseInitialized;
    }
}