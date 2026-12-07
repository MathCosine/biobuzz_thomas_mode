package org.firstinspires.ftc.teamcode.util;

import java.util.Arrays;
import java.util.Comparator;

/**
 * A lookup table that blends between rows.
 * Example: rows {60, 2650} and {72, 2750} -> get(66) = 2700.
 * Below the first row it uses the first row; above the last row it uses the last row.
 */
public class InterpTable {
    private final double[] xs;
    private final double[] ys;

    /** rows = {{x, y}, {x, y}, ...}. Order doesn't matter, it gets sorted. Needs at least 1 row. */
    public InterpTable(double[][] rows) {
        if (rows == null || rows.length == 0) {
            throw new IllegalArgumentException("table needs at least one row");
        }
        double[][] sorted = rows.clone();
        Arrays.sort(sorted, new Comparator<double[]>() {
            @Override
            public int compare(double[] a, double[] b) {
                return Double.compare(a[0], b[0]);
            }
        });
        xs = new double[sorted.length];
        ys = new double[sorted.length];
        for (int i = 0; i < sorted.length; i++) {
            xs[i] = sorted[i][0];
            ys[i] = sorted[i][1];
        }
    }

    public double get(double x) {
        if (x <= xs[0]) return ys[0];
        int last = xs.length - 1;
        if (x >= xs[last]) return ys[last];
        for (int i = 1; i <= last; i++) {
            if (x <= xs[i]) {
                double span = xs[i] - xs[i - 1];
                if (span <= 0) return ys[i];
                double t = (x - xs[i - 1]) / span;
                return ys[i - 1] + t * (ys[i] - ys[i - 1]);
            }
        }
        return ys[last];
    }

    public double minX() { return xs[0]; }
    public double maxX() { return xs[xs.length - 1]; }
    public int size() { return xs.length; }
}
