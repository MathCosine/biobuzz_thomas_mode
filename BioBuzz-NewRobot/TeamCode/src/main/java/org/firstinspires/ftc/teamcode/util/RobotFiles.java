package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Saves and loads data files on the robot, in the folder FIRST/BioBuzz/.
 * You can see these files by plugging the Control Hub into a laptop,
 * or with Android Studio's Device Explorer.
 */
public class RobotFiles {
    public static final File FOLDER = new File(AppUtil.ROOT_FOLDER, "BioBuzz");
    public static final String SHOT_TABLE = "shot_table.csv";

    /** Reads a 2-column CSV ("distance,rpm"). Returns null if the file is missing or has no rows. */
    public static double[][] readTable(String name) {
        File f = new File(FOLDER, name);
        if (!f.exists()) return null;
        List<double[]> rows = new ArrayList<>();
        BufferedReader in = null;
        try {
            in = new BufferedReader(new FileReader(f));
            String line;
            while ((line = in.readLine()) != null) {
                String[] parts = line.trim().split(",");
                if (parts.length < 2) continue;
                try {
                    rows.add(new double[]{Double.parseDouble(parts[0].trim()), Double.parseDouble(parts[1].trim())});
                } catch (NumberFormatException headerOrJunk) {
                    // skip header lines and anything that isn't two numbers
                }
            }
        } catch (IOException e) {
            return null;
        } finally {
            closeQuietly(in);
        }
        return rows.isEmpty() ? null : rows.toArray(new double[0][]);
    }

    /** Writes rows as a CSV with a header line. Returns true if it worked. */
    public static boolean writeTable(String name, String header, List<double[]> rows) {
        if (!FOLDER.exists() && !FOLDER.mkdirs()) return false;
        BufferedWriter out = null;
        try {
            out = new BufferedWriter(new FileWriter(new File(FOLDER, name)));
            out.write(header);
            out.newLine();
            for (double[] r : rows) {
                out.write(String.format(Locale.US, "%.1f,%.0f", r[0], r[1]));
                out.newLine();
            }
            return true;
        } catch (IOException e) {
            return false;
        } finally {
            closeQuietly(out);
        }
    }

    public static boolean delete(String name) {
        File f = new File(FOLDER, name);
        return !f.exists() || f.delete();
    }

    private static void closeQuietly(java.io.Closeable c) {
        if (c == null) return;
        try {
            c.close();
        } catch (IOException ignored) {
        }
    }
}
