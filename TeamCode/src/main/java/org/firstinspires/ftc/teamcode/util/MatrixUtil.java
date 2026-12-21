package org.firstinspires.ftc.teamcode.util;

/** Row operations and Gauss-Jordan elimination on a matrix (rows are double[]). */
public final class MatrixUtil {

    private MatrixUtil() {}

    public static double[] multiplyRow(double[] row, double p) {
        double[] outPut = new double[row.length];
        for (int i = 0; i < row.length; i++) {
            outPut[i] = row[i] * p;

        }
        return outPut;
    }

    public static double[] rowAddition(double[] row, double[] row2, double p) {
        double[] outPut = new double[row.length];
        double[] temp = multiplyRow(row2, p);
        for (int i = 0; i < row.length; i++) {
            outPut[i] = row[i] + temp[i];
        }
        return outPut;
    }

    public static void swapRows(double[][] mat, int i, int j) {
        double[] temp = mat[i];
        mat[i] = mat[j];
        mat[j] = temp;
    }

    public static double[][] diagonalizationMatrix(double[][] mat) {
        int rows = mat.length;
        int cols = mat[0].length;
        for (int i = 0; i < rows; i++) {
            int maxRow = i;
            for (int k = i + 1; k < rows; k++) {
                if (Math.abs(mat[k][i]) > Math.abs(mat[maxRow][i])) {
                    maxRow = k;
                }
            }
            swapRows(mat, i, maxRow);
            double pivot = mat[i][i];
            if (Math.abs(pivot) > 1e-9) {
                mat[i] = multiplyRow(mat[i], 1 / pivot);
                for (int k = 0; k < rows; k++) {
                    if (k == i) continue;
                    double factor = mat[k][i];
                    mat[k] = rowAddition(mat[k], mat[i], -factor);
                }
            }
        }
        return mat;
    }
}
