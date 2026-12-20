package org.firstinspires.ftc.teamcode.Util;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.Locale;

/**
 * The robot position, kept between OpModes (autonomous -> TeleOp).
 * Always in FIELD coordinates, like the autonomous paths.
 * fieldPose is lost when the robot app restarts, so the end of the last
 * autonomous is also saved to a file on the robot.
 */
public final class PoseStorage {
    private PoseStorage() {}

    public static Pose fieldPose = null; // null = nothing saved

    private static final File FILE = new File(AppUtil.FIRST_FOLDER, "auto_end_pose.txt");

    /** Call at the end of an autonomous. */
    public static void save() {
        if (fieldPose == null) return;
        ReadWriteFile.writeFile(FILE, String.format(Locale.US, "%.3f,%.3f,%.5f",
                fieldPose.x(), fieldPose.y(), fieldPose.heading()));
    }

    /** Where the last autonomous ended, or null if there is none. */
    public static Pose load() {
        if (!FILE.exists()) return null;
        try {
            String[] v = ReadWriteFile.readFile(FILE).trim().split(",");
            return new Pose(Double.parseDouble(v[0]), Double.parseDouble(v[1]),
                    Double.parseDouble(v[2]));
        } catch (RuntimeException e) {
            return null; // broken file
        }
    }
}
