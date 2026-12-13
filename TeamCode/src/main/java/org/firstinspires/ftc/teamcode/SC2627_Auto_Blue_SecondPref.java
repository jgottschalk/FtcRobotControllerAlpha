package org.firstinspires.ftc.teamcode;


import android.text.TextUtils;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

@Autonomous(name="SC2627 Auto Blue Second Preference", group="Robot")
public class SC2627_Auto_Blue_SecondPref extends SC2627Base {

    private static final String WEBCAM_CONFIG_NAME = "Webcam 1";

    // The AprilTag cluster the camera sees from the start position once the hive has tipped
    // (none is seen before the tip). Blue confirmed by test; red assumed to match, not yet tested.
    private static final String BLUE_APRIL_TAG_ID = "BLUE SCORING";
    private static final String RED_APRIL_TAG_ID = "RED SCORING";

    static final double LAUNCH_TIMEOUT_SECONDS = 12.0;

    // After the second shot, intake mode runs this long to push a stuck artifact through to the windmill
    static final double INTAKE_BURST_SECONDS = 1.0;

    // Shake: when the intake burst starts, the robot makes quick forward and back pulses to nudge a
    // stuck artifact off the gap between the intake and the robot floor, then drives back to its
    // shooting position. The size of the shake is set by SHAKE_POWER and SHAKE_PULSE_SECONDS.
    static final int SHAKE_PULSES = 2;                  // forward-and-back pairs
    static final double SHAKE_POWER = 0.4;              // drive power for each pulse
    static final double SHAKE_PULSE_SECONDS = 0.1;      // how long each forward or back pulse lasts
    static final double SHAKE_RETURN_TIMEOUT_SECONDS = 2.0; // longest time allowed to drive back

    //start: hive's down side, same x as first preference, touching the south wall,
    //facing the opposite way to first preference so the robot can shoot
    static class START_POSITION {
        public final static double x = 9;
        public final static double y = -65;
        public final static double heading = (3 * Math.PI) / 2;
    }

    //park: south part of the blue parking area, leaving the north part for our alliance partner
    static class END_POSITION {
        public final static double x = 54;
        public final static double y = -50;
        public final static double heading = Math.PI;
    }

    static final double WAIT_FOR_TIP_SECONDS = 20.0; //TODO

    static final double DRIVE_TIMEOUT_SECONDS = 8.0;

    private final ElapsedTime stepTimer = new ElapsedTime();

    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;
    private String state = "";

    // Why the launch ended, shown after parking and written to the log (tag SC2627)
    private String launchEndReason = "launch not started";

    // Intake burst state, shared by shoot() and startBurstAndShake()
    private final ElapsedTime burstTimer = new ElapsedTime();
    private boolean burstActive = false;

    // Where the robot is when shoot() starts; every shake returns here, so repeated shakes can't drift
    private double shootX, shootY, shootHeading;

    // Every tag seen while waiting for the tip, shown after parking and written to the log (tag SC2627).
    // Names are in quotes so a stray space or different capital letter is visible.
    private final Set<String> tagsSeen = new LinkedHashSet<>();

    private void initAprilTag() {

        // Create the AprilTag processor the easy way.
        aprilTag = AprilTagProcessor.easyCreateWithDefaults();

        // Longest detection range (fewer frames per second). The robot is stationary while
        // watching for the tip, so the lower frame rate doesn't matter.
        aprilTag.setDecimation(1);

        // Create the vision portal the easy way.
        visionPortal = VisionPortal.easyCreateWithDefaults(
                hardwareMap.get(WebcamName.class, WEBCAM_CONFIG_NAME),
                aprilTag
        );

        visionPortal.resumeStreaming();
    }

    // The routine is written in blue coordinates. The red auto overrides isRed() to return true,
    // and every target moves to the opposite side of the field: north <-> south, east <-> west,
    // and the robot faces the opposite way (x -> -x, y -> -y, heading -> heading + PI).
    protected boolean isRed() { return false; }

    protected double mx(double blueX) { return isRed() ? -blueX : blueX; }

    protected double my(double blueY) { return isRed() ? -blueY : blueY; }

    // Normalised so the red start heading written to the Pinpoint is -PI..PI (3PI/2 + PI would be 5PI/2)
    protected double mh(double blueHeading) {
        return isRed() ? GoToPositionController.normalizeAngle(blueHeading + Math.PI) : blueHeading;
    }

    protected String tipTagName() { return isRed() ? RED_APRIL_TAG_ID : BLUE_APRIL_TAG_ID; }

    @Override
    public void runOpMode() {

        state = "INIT";

        super.initRobot(isRed() ? GoToPositionController.START_POS.RED : GoToPositionController.START_POS.BLUE, false);

        // Start on the hive's down side (overrides the controller's second-preference start)
        positionController.setPose(mx(START_POSITION.x), my(START_POSITION.y), mh(START_POSITION.heading));

        // Start the camera during INIT, so it is already streaming when the match starts
        initAprilTag();

        waitForStart();
        startSegmentTiming();

        //1. watch for the hive tip; shoot only once it has tipped
        state = "VISION";
        boolean hiveTipped = false;
        stepTimer.reset();
        while (opModeIsActive() && !hiveTipped && stepTimer.seconds() < WAIT_FOR_TIP_SECONDS) {
            hiveTipped = telemetryAprilTag();
            updatePose();
            telemetry.addData("STATE: ", state);
            telemetry.update();
            sleep(20);
        }

        // The camera isn't needed after this; closing it frees the processor
        visionPortal.close();

        if (hiveTipped) {
            state = "SHOOTING";
            shoot();
            endSegment("1. tip seen + shoot");
            state = "PARKING AFTER SHOOTING";
        } else {
            endSegment("1. no tip, did not shoot");
            state = "PARKING AFTER TIME OUT";
        }

        //2. go to end position, park
        super.positionController.setTargetAndPlanPath(
                mx(END_POSITION.x),
                my(END_POSITION.y),
                mh(END_POSITION.heading));
        go();
        endSegment("2. park");

        // Keep the saved pose fresh until autonomous ends, so TeleOp gets it even if the routine finished early.
        // The segment times stay on the Driver Station screen.
        while (opModeIsActive()) {
            updatePose();
            fwOperate.update();
            addSegmentTelemetry();
            telemetry.addData("Launch ended", launchEndReason);
            telemetry.addData("Waiting for tag", "'%s'", tipTagName());
            telemetry.addData("Tags seen", tagsSeen.isEmpty() ? "none" : TextUtils.join(", ", tagsSeen));
            telemetry.addData("STATE: ", state);
            telemetry.update();
        }


    }

    // Read odometry and save the pose for TeleOp. Called every loop so the latest pose is saved
    // even if autonomous is stopped by the timer partway through a step.
    private void updatePose() {
        positionController.odometry();
        // Only save a good reading. A Pinpoint read that fails (for example while the OpMode is being
        // stopped) comes back as zeros, and saving that would hand TeleOp a pose of (0, 0).
        if (!isStopRequested() && positionController.isPinpointReady()) {
            PoseStorage.save(positionController.getX(), positionController.getY(), positionController.getHeading());
        }
    }

    protected void shoot() {
        // Same order as TeleOp: intake off, flywheel on, then launch.
        // setSpinning(true) rather than activateOuttakeMode(): that toggles, so the second
        // shoot() would turn the flywheel off and wait forever for it to be ready.
        deactivateIntakeMode();
        updatePose();
        shootX = positionController.getX();
        shootY = positionController.getY();
        shootHeading = positionController.getHeading();
        fwOperate.setSpinning(true);
        fwOperate.launch();
        stepTimer.reset();
        boolean firstBurstDone = false;
        burstActive = false;
        int shotsBeforeRestart = 0;   // shots counted by earlier launches, when the launch is restarted
        int totalShots = 0;
        launchEndReason = "stopped";
        while (opModeIsActive()) {
            totalShots = shotsBeforeRestart + fwOperate.getShotCount();
            if (stepTimer.seconds() > LAUNCH_TIMEOUT_SECONDS) {
                launchEndReason = String.format("time limit, %d shots", totalShots);
                fwOperate.stop();
                fwOperate.stopWindmill();
                break;
            }
            if (fwOperate.idle()) {
                if (totalShots >= 4) {
                    launchEndReason = String.format("4 shots in %.1f s", stepTimer.seconds());
                    break;
                }
                // The launch waits only WINDMILL_TIME_SECONDS for each artifact, so it ended because no
                // artifact arrived: one is probably stuck. Start the launch again (the flywheel is still
                // spinning), and run the intake burst and shake to free the stuck artifact.
                shotsBeforeRestart = totalShots;
                fwOperate.launch();
                startBurstAndShake();
                firstBurstDone = true;
            }
            // First intake burst and shake: once the second shot is counted
            if (!firstBurstDone && totalShots >= 2) {
                startBurstAndShake();
                firstBurstDone = true;
            }
            // Each intake burst stops after INTAKE_BURST_SECONDS
            if (burstActive && burstTimer.seconds() >= INTAKE_BURST_SECONDS) {
                deactivateIntakeMode();
                burstActive = false;
            }
            updatePose();
            fwOperate.update();
            fwOperate.addTelemetry(telemetry);
            telemetry.addData("Shots counted (all launches)", totalShots);
            telemetry.update();
        }
        deactivateIntakeMode();   // in case the launch ended during the burst
        positionController.stopMotors();   // in case the launch ended during the shake
        fwOperate.stop();   // launch done: spin the flywheel down
        RobotLog.ii("SC2627", "Launch ended: %s", launchEndReason);
    }

    // Intake on, then shake. The windmill is stopped whenever this is called (it stops after every
    // counted shot, and when the launch ends), and shake() doesn't call fwOperate.update(), so
    // nothing is fed until the robot is back at its shooting position.
    private void startBurstAndShake() {
        activateIntakeMode();
        burstTimer.reset();
        burstActive = true;
        shake();
    }

    // Quick forward and back pulses, then drive back to the shooting position recorded when shoot()
    // started, within POSITION_TOLERANCE_INCHES and with the same heading.
    private void shake() {
        for (int i = 0; i < SHAKE_PULSES && opModeIsActive(); i++) {
            drivePulse(SHAKE_POWER);
            drivePulse(-SHAKE_POWER);
        }
        positionController.stopMotors();

        positionController.setTargetPositionAndPath(shootX, shootY, shootHeading);
        ElapsedTime returnTimer = new ElapsedTime();
        while (opModeIsActive() && returnTimer.seconds() < SHAKE_RETURN_TIMEOUT_SECONDS) {
            updatePose();
            if (positionController.autoAssistDrive()) {
                break;
            }
        }
        positionController.stopMotors();
    }

    // Drives all four wheels at the given power for SHAKE_PULSE_SECONDS
    private void drivePulse(double power) {
        setDrivePower(power);
        ElapsedTime pulseTimer = new ElapsedTime();
        while (opModeIsActive() && pulseTimer.seconds() < SHAKE_PULSE_SECONDS) {
            updatePose();
        }
    }

    // All four drive wheels at the same power: positive drives forward, negative drives back
    private void setDrivePower(double power) {
        frontLeftDrive.setPower(power);
        backLeftDrive.setPower(power);
        frontRightDrive.setPower(power);
        backRightDrive.setPower(power);
    }

    protected void go() {
        stepTimer.reset();
        while (opModeIsActive() && stepTimer.seconds() < DRIVE_TIMEOUT_SECONDS) {
            updatePose();
            boolean arrived = positionController.autoAssistDrive();
            positionController.logState("go");
            if (arrived) {
                break;
            }
            fwOperate.update();
            positionController.addTelemetry();
            telemetry.update();
        }
        positionController.stopMotors();
    }

    /**
     * Adds telemetry for every AprilTag the camera sees (same as ConceptAprilTagEasy.telemetryAprilTag()),
     * and returns true if this alliance's hive tip tag (tipTagName()) is one of them.
     */
    private boolean telemetryAprilTag() {

        boolean tipSeen = false;

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        telemetry.addData("# AprilTags Detected", currentDetections.size());

        for (AprilTagDetection detection : currentDetections) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection singleDet = (AprilTagSingleDetection) detection;
                if (singleDet.metadata != null) {
                    telemetry.addLine(String.format("\n==== (ID %d) %s", singleDet.id, singleDet.metadata.name));
                    recordTagSeen(String.format("ID %d '%s'", singleDet.id, singleDet.metadata.name));
                    telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
                    telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
                    telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
                    // Inside the null check: a tag that isn't in the library has no metadata
                    if (singleDet.metadata.name.equals(tipTagName())) {
                        tipSeen = true;
                    }
                } else {
                    telemetry.addLine(String.format("\n==== (ID %d) Unknown", singleDet.id));
                    recordTagSeen(String.format("ID %d Unknown", singleDet.id));
                    telemetry.addLine(String.format("Center %6.0f %6.0f   (pixels)", singleDet.center.x, singleDet.center.y));
                }
            } else {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                telemetry.addLine(String.format("\n==== Tag Cluster (%s)", clusterDet.metadata.name));
                recordTagSeen(String.format("Cluster '%s'", clusterDet.metadata.name));
                telemetry.addLine(String.format("Percent tags found: %d", clusterDet.percentClusterFound));
                telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
                telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
                telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
                if (clusterDet.metadata.name.equals(tipTagName())) {
                    tipSeen = true;
                }
            }
        }

        return tipSeen;
    }

    // Remembers a tag the first time it is seen, and writes it to the log once
    private void recordTagSeen(String tag) {
        if (tagsSeen.add(tag)) {
            RobotLog.ii("SC2627", "AprilTag seen: %s (waiting for '%s') at %.1f s",
                    tag, tipTagName(), m_segmentTimer.seconds());
        }
    }

}
