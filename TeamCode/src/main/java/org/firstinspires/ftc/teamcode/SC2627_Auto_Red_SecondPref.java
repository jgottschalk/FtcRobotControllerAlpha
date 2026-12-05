package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Red alliance autonomous: the blue second preference routine on the opposite side of the field,
 * waiting for the "RED AUDIENCE" tag. Change the routine in SC2627_Auto_Blue_SecondPref;
 * this class picks it up automatically.
 */
@Autonomous(name="SC2627 Auto Red Second Preference", group="Robot")
public class SC2627_Auto_Red_SecondPref extends SC2627_Auto_Blue_SecondPref {

    @Override
    protected boolean isRed() { return true; }
}
