package org.firstinspires.ftc.teamcode;


import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

@Autonomous(name="SC2627 Auto Blue Second Preference", group="Robot")
public class SC2627_Auto_Blue_SecondPref extends SC2627Base {

    private static final String WEBCAM_CONFIG_NAME = "Webcam 1";

    // The AprilTag that shows when the hive has tipped, for each alliance
    private static final String BLUE_APRIL_TAG_ID = "BLUE AUDIENCE";
    private static final String RED_APRIL_TAG_ID = "RED AUDIENCE";

    static final double LAUNCH_TIMEOUT_SECONDS = 8.0;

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

    private void initAprilTag() {

        // Create the AprilTag processor the easy way.
        aprilTag = AprilTagProcessor.easyCreateWithDefaults();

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
        fwOperate.setSpinning(true);
        fwOperate.launch();
        stepTimer.reset();
        while (opModeIsActive() && !fwOperate.idle()) {
            if (stepTimer.seconds() > LAUNCH_TIMEOUT_SECONDS) {
                fwOperate.stop();
                fwOperate.stopWindmill();
                break;
            }
            updatePose();
            fwOperate.update();
            fwOperate.addTelemetry(telemetry);
            telemetry.update();
        }
        fwOperate.stop();   // launch done: spin the flywheel down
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
                    telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
                    telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
                    telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
                    // Inside the null check: a tag that isn't in the library has no metadata
                    if (singleDet.metadata.name.equals(tipTagName())) {
                        tipSeen = true;
                    }
                } else {
                    telemetry.addLine(String.format("\n==== (ID %d) Unknown", singleDet.id));
                    telemetry.addLine(String.format("Center %6.0f %6.0f   (pixels)", singleDet.center.x, singleDet.center.y));
                }
            } else {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                telemetry.addLine(String.format("\n==== Tag Cluster (%s)", clusterDet.metadata.name));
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

}
