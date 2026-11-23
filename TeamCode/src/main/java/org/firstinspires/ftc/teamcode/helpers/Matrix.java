
package paths.geometry;

import java.util.Iterator;
import java.util.NoSuchElementException;
import java.util.function.BiFunction;
import java.util.function.Function;

public final class Matrix<T extends Number> implements Iterable<Double> {

    private final double[][] data;
    private final int rows;
    private final int columns;

    private Matrix(double[][] values) {
        if (values == null || values.length == 0 || values[0] == null || values[0].length == 0) {
            throw new IllegalArgumentException("Matrix cannot be empty");
        }

        rows = values.length;
        columns = values[0].length;
        data = new double[rows][columns];

        for (int i = 0; i < rows; i++) {
            if (values[i] == null || values[i].length != columns) {
                throw new IllegalArgumentException("Matrix must be rectangular");
            }

            System.arraycopy(values[i], 0, data[i], 0, columns);
        }
    }

    // Factory methods

    public static Matrix<Double> of(double[][] values) {
        return new Matrix<>(values);
    }

    public static Matrix<Double> of(double[] values) {
        if (values == null || values.length == 0) {
            throw new IllegalArgumentException("Vector cannot be empty");
        }

        double[][] result = new double[1][values.length];
        System.arraycopy(values, 0, result[0], 0, values.length);

        return new Matrix<>(result);
    }

    public static Matrix<Double> identity(int size) {
        if (size < 1) {
            throw new IllegalArgumentException("Size must be positive");
        }

        double[][] result = new double[size][size];

        for (int i = 0; i < size; i++) {
            result[i][i] = 1.0;
        }

        return new Matrix<>(result);
    }

    // Dimensions

    public int getRows() {
        return rows;
    }

    public int getColumns() {
        return columns;
    }

    // Access

    public double get(int row, int column) {
        return data[row][column];
    }

    public double[][] toDoubleArray() {
        double[][] result = new double[rows][columns];

        for (int i = 0; i < rows; i++) {
            System.arraycopy(data[i], 0, result[i], 0, columns);
        }

        return result;
    }

    // Transpose

    public Matrix<Double> transpose() {
        double[][] result = new double[columns][rows];

        for (int i = 0; i < rows; i++) {
            for (int j = 0; j < columns; j++) {
                result[j][i] = data[i][j];
            }
        }

        return new Matrix<>(result);
    }

    // Matrix multiplication

    public Matrix<Double> multiply(Matrix<?> other) {
        if (other == null || columns != other.rows) {
            throw new IllegalArgumentException("Matrix multiplication dimension mismatch");
        }

        double[][] result = new double[rows][other.columns];

        for (int i = 0; i < rows; i++) {
            for (int j = 0; j < other.columns; j++) {
                double sum = 0;

                for (int k = 0; k < columns; k++) {
                    sum += data[i][k] * other.data[k][j];
                }

                result[i][j] = sum;
            }
        }

        return new Matrix<>(result);
    }

    // Scalar multiplication

    public Matrix<Double> multiply(double scalar) {
        double[][] result = new double[rows][columns];

        for (int i = 0; i < rows; i++) {
            for (int j = 0; j < columns; j++) {
                result[i][j] = data[i][j] * scalar;
            }
        }

        return new Matrix<>(result);
    }

    // Addition

    public Matrix<Double> add(Matrix<?> other) {
        checkDimensions(other);

        double[][] result = new double[rows][columns];

        for (int i = 0; i < rows; i++) {
            for (int j = 0; j < columns; j++) {
                result[i][j] = data[i][j] + other.data[i][j];
            }
        }

        return new Matrix<>(result);
    }

    // Scalar addition

    public Matrix<Double> add(double scalar) {
        double[][] result = new double[rows][columns];

        for (int i = 0; i < rows; i++) {
            for (int j = 0; j < columns; j++) {
                result[i][j] = data[i][j] + scalar;
            }
        }

        return new Matrix<>(result);
    }

    // Subtraction

    public Matrix<Double> subtract(Matrix<?> other) {
        checkDimensions(other);

        double[][] result = new double[rows][columns];

        for (int i = 0; i < rows; i++) {
            for (int j = 0; j < columns; j++) {
                result[i][j] = data[i][j] - other.data[i][j];
            }
        }

        return new Matrix<>(result);
    }

    // Scalar subtraction

    public Matrix<Double> subtract(double scalar) {
        return add(-scalar);
    }

    // Element mapping

    public Matrix<Double> map(Function<Double, Double> function) {
        double[][] result = new double[rows][columns];

        for (int i = 0; i < rows; i++) {
            for (int j = 0; j < columns; j++) {
                result[i][j] = function.apply(data[i][j]);
            }
        }

        return new Matrix<>(result);
    }

    // Indexed element mapping

    public Matrix<Double> mapIndexed(TriFunction<Integer, Integer, Double, Double> function) {
        double[][] result = new double[rows][columns];

        for (int i = 0; i < rows; i++) {
            for (int j = 0; j < columns; j++) {
                result[i][j] = function.apply(i, j, data[i][j]);
            }
        }

        return new Matrix<>(result);
    }

    // Element-wise operation between matrices

    public Matrix<Double> zip(
            Matrix<?> other,
            BiFunction<Double, Double, Double> function
    ) {
        checkDimensions(other);

        double[][] result = new double[rows][columns];

        for (int i = 0; i < rows; i++) {
            for (int j = 0; j < columns; j++) {
                result[i][j] = function.apply(
                        data[i][j],
                        other.data[i][j]
                );
            }
        }

        return new Matrix<>(result);
    }

    // Dimension validation

    private void checkDimensions(Matrix<?> other) {
        if (other == null ||
                rows != other.rows ||
                columns != other.columns) {
            throw new IllegalArgumentException("Matrix dimension mismatch");
        }
    }

    // Iterable support

    @Override
    public Iterator<Double> iterator() {
        return new Iterator<Double>() {

            private int index = 0;

            @Override
            public boolean hasNext() {
                return index < rows * columns;
            }

            @Override
            public Double next() {
                if (!hasNext()) {
                    throw new NoSuchElementException();
                }

                int row = index / columns;
                int column = index % columns;

                index++;

                return data[row][column];
            }
        };
    }

    // Three-argument functional interface

    @FunctionalInterface
    public interface TriFunction<A, B, C, R> {
        R apply(A a, B b, C c);
    }

    // Debugging

    @Override
    public String toString() {
        StringBuilder builder = new StringBuilder();

        for (int i = 0; i < rows; i++) {
            builder.append("[ ");

            for (int j = 0; j < columns; j++) {
                builder.append(data[i][j]);

                if (j < columns - 1) {
                    builder.append(", ");
                }
            }

            builder.append(" ]");

            if (i < rows - 1) {
                builder.append("\n");
            }
        }

        return builder.toString();
    }
}
