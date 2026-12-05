package org.firstinspires.ftc.teamcode.flywheel;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;

/**
 * The colour sensor alpha value that stops the windmill (it stops when alpha is at or below this).
 * Lighting differs between venues, so it is measured at each venue with the
 * "Calibrate Windmill Sensor" OpMode and saved in the Robot Controller's settings folder.
 */
public class WindmillSensorThreshold {

    /** Used until a calibration has been saved (the value from the scrimmage). */
    public static final double DEFAULT_ALPHA = 33.0;

    private static final String FILE_NAME = "WindmillAlphaThreshold.txt";

    private static File file() {
        return AppUtil.getInstance().getSettingsFile(FILE_NAME);
    }

    /** The saved threshold, or DEFAULT_ALPHA if none has been saved or the file can't be read. */
    public static double load() {
        try {
            File f = file();
            if (!f.exists()) {
                return DEFAULT_ALPHA;
            }
            return Double.parseDouble(ReadWriteFile.readFile(f).trim());
        } catch (Exception e) {
            return DEFAULT_ALPHA;
        }
    }

    public static void save(double alphaThreshold) {
        ReadWriteFile.writeFile(file(), Double.toString(alphaThreshold));
    }

    /** True if a calibration has been saved on this Robot Controller. */
    public static boolean isSaved() {
        return file().exists();
    }
}
