package org.firstinspires.ftc.teamcode.util;

import java.util.ArrayList;
import java.util.List;

/**
 * Shooter RPM by distance, fitted as an exponential decay with a floor:
 *
 *     RPM = a + b * exp(-c * (d - d0))
 *
 *   a  = the floor: the RPM far away
 *   b  = how far above the floor the closest shot is
 *   c  = how fast the RPM drops with distance
 *   d0 = the smallest measured distance (only shifts the formula, so the
 *        numbers stay small and the fit is stable)
 *
 * Unlike the old polynomial, the curve does NOT pass through every sample.
 * It is the least-squares best fit through all of them, so noisy samples
 * average out on their own: add every raw measurement, no grouping needed.
 * More samples only make it better.
 */
public class calculateShootPower {

    private final double a, b, c, d0;
    private final double minDistance, maxDistance;
    private final double rSquared;

    private calculateShootPower(double a, double b, double c, double d0,
                                double minDistance, double maxDistance, double rSquared) {
        this.a = a;
        this.b = b;
        this.c = c;
        this.d0 = d0;
        this.minDistance = minDistance;
        this.maxDistance = maxDistance;
        this.rSquared = rSquared;
    }

    /** RPM for a distance. Does not clamp: see calculateVelocityClamped. */
    public double calculateVelocity(double d) {
        return a + b * Math.exp(-c * (d - d0));
    }

    /** RPM for a distance, with the distance held inside the measured range. */
    public double calculateVelocityClamped(double d) {
        return calculateVelocity(Math.max(minDistance, Math.min(maxDistance, d)));
    }

    /** {a, b, c, d0} of RPM = a + b * exp(-c * (d - d0)) */
    public double[] getParameters() {
        return new double[]{a, b, c, d0};
    }

    /** Kept so old callers still compile. Returns {a, b, c, d0}, not polynomial coefficients. */
    @Deprecated
    public double[] getPolynomial() {
        return getParameters();
    }

    /** How well the curve fits the samples: 1 = perfect, 0 = no better than the average RPM. */
    public double getRSquared() {
        return rSquared;
    }

    public double getMinDistance() {
        return minDistance;
    }

    public double getMaxDistance() {
        return maxDistance;
    }

    // ---------------------------------------------------------------------

    public static class Builder {
        private final List<double[]> samplesList = new ArrayList<>();

        public Builder() {}

        public Builder addSample(double d, double p) {
            samplesList.add(new double[]{d, p});
            return this;
        }

        /** Returns null if there are fewer than 3 samples or fewer than 2 different distances. */
        public calculateShootPower build() {
            int n = samplesList.size();
            if (n < 3) return null;

            double minD = Double.MAX_VALUE, maxD = -Double.MAX_VALUE;
            for (double[] s : samplesList) {
                minD = Math.min(minD, s[0]);
                maxD = Math.max(maxD, s[0]);
            }
            if (maxD - minD < 1e-9) return null;
            double d0 = minD;

            // For a fixed c, a and b are plain linear least squares.
            // So: scan c on a log scale, then narrow it down around the best one.
            double bestC = 0, bestSse = Double.MAX_VALUE;
            for (int i = 0; i <= 400; i++) {
                double c = Math.pow(10, -3 + i * 4.5 / 400);   // 0.001 .. ~31.6
                double sse = fitForC(c, d0)[2];
                if (sse < bestSse) {
                    bestSse = sse;
                    bestC = c;
                }
            }
            double lo = bestC / 1.03, hi = bestC * 1.03;
            for (int k = 0; k < 80; k++) {
                double m1 = lo + (hi - lo) / 3, m2 = hi - (hi - lo) / 3;
                if (fitForC(m1, d0)[2] < fitForC(m2, d0)[2]) hi = m2;
                else lo = m1;
            }
            double c = (lo + hi) / 2;
            double[] ab = fitForC(c, d0);

            double mean = 0;
            for (double[] s : samplesList) mean += s[1];
            mean /= n;
            double sst = 0;
            for (double[] s : samplesList) sst += (s[1] - mean) * (s[1] - mean);
            double r2 = sst > 0 ? 1 - ab[2] / sst : 1;

            return new calculateShootPower(ab[0], ab[1], c, d0, minD, maxD, r2);
        }

        /** {a, b, sse} for a fixed c. */
        private double[] fitForC(double c, double d0) {
            double n = samplesList.size(), sz = 0, szz = 0, sy = 0, szy = 0;
            for (double[] s : samplesList) {
                double z = Math.exp(-c * (s[0] - d0));
                sz += z;
                szz += z * z;
                sy += s[1];
                szy += z * s[1];
            }
            double det = n * szz - sz * sz;
            if (Math.abs(det) < 1e-12) return new double[]{sy / n, 0, Double.MAX_VALUE};
            double b = (n * szy - sz * sy) / det;
            double a = (sy - b * sz) / n;
            double sse = 0;
            for (double[] s : samplesList) {
                double e = s[1] - (a + b * Math.exp(-c * (s[0] - d0)));
                sse += e * e;
            }
            return new double[]{a, b, sse};
        }
    }
}
