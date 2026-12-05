package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.flywheel.WindmillSensorThreshold;

/*
 * Measures the windmill colour sensor at a venue and saves the alpha threshold that stops the windmill.
 * Run once at each venue, before matches, under the venue's lighting.
 *
 * Controls (gamepad1):
 *   hold d-pad right   turn the windmill slowly, to put it in position
 *   Cross              record "STOP" (windmill in the position where it should stop)
 *   Circle             record "KEEP GOING" (windmill in a position where it should keep turning)
 *   Triangle           save the threshold (halfway between the two recordings)
 *
 * The windmill stops when alpha is at or below the threshold, so the STOP reading must be lower
 * than the KEEP GOING reading. The OpMode refuses to save if it isn't.
 */
@TeleOp(name = "Calibrate Windmill Sensor", group = "Calibration")
public class WindmillSensorCalibrationOpMode extends LinearOpMode {

    // Each recording averages this many sensor reads, to smooth out flicker from the lights
    private static final int SAMPLES = 25;

    private RevColorSensorV3 color;

    @Override
    public void runOpMode() {
        color = hardwareMap.get(RevColorSensorV3.class, "color");
        CRServo windMill = hardwareMap.get(CRServo.class, "windmill");
        windMill.setDirection(CRServo.Direction.FORWARD);
        windMill.setPower(0.0);

        double stopAlpha = -1;
        double goAlpha = -1;
        String message = "Record STOP (Cross) and KEEP GOING (Circle), then save (Triangle)";

        telemetry.addLine("Windmill sensor calibration ready. Press Start.");
        telemetry.addData("Current saved threshold", "%.1f%s", WindmillSensorThreshold.load(),
                WindmillSensorThreshold.isSaved() ? "" : " (default, never calibrated)");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {

            windMill.setPower(gamepad1.dpad_right ? 0.1 : 0.0);

            boolean crossPressed = gamepad1.aWasPressed();
            boolean circlePressed = gamepad1.bWasPressed();
            boolean trianglePressed = gamepad1.yWasPressed();

            if (crossPressed) {
                stopAlpha = averageAlpha();
                message = String.format("STOP recorded: %.1f", stopAlpha);
            }
            if (circlePressed) {
                goAlpha = averageAlpha();
                message = String.format("KEEP GOING recorded: %.1f", goAlpha);
            }
            if (trianglePressed) {
                if (stopAlpha < 0 || goAlpha < 0) {
                    message = "NOT SAVED: record both STOP (Cross) and KEEP GOING (Circle) first";
                } else if (stopAlpha >= goAlpha) {
                    message = String.format("NOT SAVED: STOP (%.1f) must be lower than KEEP GOING (%.1f). "
                            + "Check the windmill positions and record again.", stopAlpha, goAlpha);
                } else {
                    double threshold = (stopAlpha + goAlpha) / 2.0;
                    WindmillSensorThreshold.save(threshold);
                    message = String.format("SAVED threshold %.1f", threshold);
                }
            }

            telemetry.addLine(message);
            telemetry.addData("Live alpha", color.alpha());
            telemetry.addData("Live distance (cm)", "%.2f", color.getDistance(DistanceUnit.CM));
            telemetry.addData("STOP reading", stopAlpha < 0 ? "not recorded" : String.format("%.1f", stopAlpha));
            telemetry.addData("KEEP GOING reading", goAlpha < 0 ? "not recorded" : String.format("%.1f", goAlpha));
            telemetry.addData("Saved threshold", "%.1f%s", WindmillSensorThreshold.load(),
                    WindmillSensorThreshold.isSaved() ? "" : " (default)");
            telemetry.addLine("Hold d-pad right to turn the windmill | Cross: STOP | Circle: KEEP GOING | Triangle: save");
            telemetry.update();
        }

        windMill.setPower(0.0);
    }

    /** Average of SAMPLES alpha readings (about half a second). */
    private double averageAlpha() {
        double sum = 0;
        for (int i = 0; i < SAMPLES && opModeIsActive(); i++) {
            sum += color.alpha();
            sleep(20);
        }
        return sum / SAMPLES;
    }
}
