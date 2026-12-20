package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/*
 * Progressive alignment test for the two feeder servos (left_feeder, right_feeder), before testing
 * the full Circle swing in TeleOp. Only the feeders move.
 *
 * At Start both feeders move to the start position (loader raised), FEEDER_START_POSITION in SC2627Base.
 *
 * Controls (gamepad1):
 *   d-pad down   lower both feeders about 5 degrees, toward the floor
 *   d-pad up     raise both feeders about 5 degrees, back toward the start position
 *   Circle       full swing (FEEDER_SWING_DEGREES from the start); press again to return to the start
 *
 * When the loader reaches the floor, the "degrees from start" shown on the screen is the swing to
 * type into FEEDER_SWING_DEGREES in SC2627Base.
 */
@TeleOp(name = "Calibrate Feeders", group = "Calibration")
public class FeederCalibrationOpMode extends LinearOpMode {

    // One press = about 5 degrees of servo travel
    private static final double STEP_DEGREES = 5.0;

    @Override
    public void runOpMode() {
        Servo leftFeeder = hardwareMap.get(Servo.class, "left_feeder");
        Servo rightFeeder = hardwareMap.get(Servo.class, "right_feeder");
        // Same directions as SC2627Base, so the two feeders move as mirror images
        leftFeeder.setDirection(Servo.Direction.FORWARD);
        rightFeeder.setDirection(Servo.Direction.REVERSE);

        // "Down" (toward the floor) is the direction the Circle swing goes from the start position
        double downSign = (SC2627Base.FEEDER_SWUNG_POSITION >= SC2627Base.FEEDER_START_POSITION) ? 1.0 : -1.0;
        double step = STEP_DEGREES / SC2627Base.FEEDER_RANGE_DEGREES;

        telemetry.addLine("Nothing moves until Start.");
        telemetry.addLine("At Start, both feeders move to the start position (loader raised).");
        telemetry.addLine("Keep hands clear. Press Stop if a feeder pushes into the frame.");
        telemetry.update();

        waitForStart();

        double position = SC2627Base.FEEDER_START_POSITION;
        leftFeeder.setPosition(position);
        rightFeeder.setPosition(position);

        while (opModeIsActive()) {
            if (gamepad1.dpadDownWasPressed()) {
                position += downSign * step;
            } else if (gamepad1.dpadUpWasPressed()) {
                position -= downSign * step;
            } else if (gamepad1.bWasPressed()) {
                // Circle: to the full swing, or back to the start if already there
                boolean atSwing = Math.abs(position - SC2627Base.FEEDER_SWUNG_POSITION) < 1e-6;
                position = atSwing ? SC2627Base.FEEDER_START_POSITION : SC2627Base.FEEDER_SWUNG_POSITION;
            }
            position = Math.max(0.0, Math.min(1.0, position));
            leftFeeder.setPosition(position);
            rightFeeder.setPosition(position);

            double degreesFromStart = (position - SC2627Base.FEEDER_START_POSITION) * downSign
                    * SC2627Base.FEEDER_RANGE_DEGREES;
            telemetry.addLine("D-pad down: lower 5 degrees.  D-pad up: raise 5 degrees.");
            telemetry.addLine(String.format("Circle: full swing (%.0f degrees) / back to start.",
                    SC2627Base.FEEDER_SWING_DEGREES));
            telemetry.addData("Feeders", "%.0f degrees from start", degreesFromStart);
            telemetry.addData("Servo position", "%.3f", position);
            telemetry.addLine("At the floor: type the degrees into FEEDER_SWING_DEGREES in SC2627Base.");
            telemetry.update();
        }
    }
}
