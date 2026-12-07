package org.firstinspires.ftc.teamcode.util;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Records numbers every loop into a spreadsheet file (CSV) on the robot,
 * e.g. FIRST/BioBuzz/shooter_2026-12-07_15-30-00.csv. Open it in Google Sheets and make a line chart.
 */
public class CsvLog {
    private BufferedWriter out;
    public final String fileName;

    public CsvLog(String prefix, String header) {
        fileName = prefix + "_" + new SimpleDateFormat("yyyy-MM-dd_HH-mm-ss", Locale.US).format(new Date()) + ".csv";
        try {
            if (!RobotFiles.FOLDER.exists()) RobotFiles.FOLDER.mkdirs();
            out = new BufferedWriter(new FileWriter(new File(RobotFiles.FOLDER, fileName)));
            out.write(header);
            out.newLine();
        } catch (IOException e) {
            out = null; // logging is optional; never crash the robot over it
        }
    }

    public void row(double... values) {
        if (out == null) return;
        try {
            StringBuilder sb = new StringBuilder();
            for (int i = 0; i < values.length; i++) {
                if (i > 0) sb.append(',');
                sb.append(String.format(Locale.US, "%.4f", values[i]));
            }
            out.write(sb.toString());
            out.newLine();
        } catch (IOException e) {
            out = null;
        }
    }

    public boolean isWorking() {
        return out != null;
    }

    public void close() {
        if (out == null) return;
        try {
            out.close();
        } catch (IOException ignored) {
        }
        out = null;
    }
}
