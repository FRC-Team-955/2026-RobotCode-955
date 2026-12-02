package frc.lib.control;

import java.util.ArrayList;

/** Fits volts = kS sign(v) + kV v + kA a + kG gravity(position). */
public final class FeedforwardCharacterization {
    public enum GravityModel {
        NONE, CONSTANT, ARM_COSINE;

        public double factor(double positionRad) {
            return switch (this) {
                case NONE -> 0;
                case CONSTANT -> 1;
                case ARM_COSINE -> Math.cos(positionRad);
            };
        }
    }

    public record Result(double kS, double kV, double kA, double kG,
                         double rmsErrorVolts, int sampleCount) {
        public double calculate(GravityModel gravity, double position, double velocity, double acceleration) {
            return kS * Math.signum(velocity) + kV * velocity + kA * acceleration
                    + kG * gravity.factor(position);
        }
    }

    private record Sample(double[] features, double volts) {}
    private final GravityModel gravity;
    private final ArrayList<Sample> samples = new ArrayList<>();
    private boolean forward;
    private boolean reverse;

    public FeedforwardCharacterization(GravityModel gravity) {
        this.gravity = java.util.Objects.requireNonNull(gravity);
    }

    public void clear() {
        samples.clear();
        forward = reverse = false;
    }

    /**
     * Voltage must be the measured voltage applied over this interval, not the next request.
     * Integrates the model over the interval, avoiding a noisy instantaneous acceleration.
     * Skip stiction and direction changes, where Coulomb friction is not described by sign(v).
     */
    public void addInterval(double previousPosition, double previousVelocity,
                            double position, double velocity, double appliedVolts, double dt) {
        if (!Double.isFinite(previousPosition) || !Double.isFinite(previousVelocity)
                || !Double.isFinite(position) || !Double.isFinite(velocity)
                || !Double.isFinite(appliedVolts) || !Double.isFinite(dt) || dt <= 0) {
            throw new IllegalArgumentException("Characterization requires finite, ordered samples");
        }
        if (samples.size() >= 10000) throw new IllegalStateException("Too many characterization samples");
        if (Math.abs(previousVelocity) < 0.05 || Math.abs(velocity) < 0.05
                || Math.signum(previousVelocity) != Math.signum(velocity)) return;
        double meanVelocity = (previousVelocity + velocity) / 2;
        double[] features = {Math.signum(velocity), meanVelocity,
                (velocity - previousVelocity) / dt,
                (gravity.factor(previousPosition) + gravity.factor(position)) / 2};
        samples.add(new Sample(features, appliedVolts));
        forward |= velocity > 0;
        reverse |= velocity < 0;
    }

    /** Rejects missing excitation, ambiguous coefficients, nonphysical models, and poor fits. */
    public Result fit(double maxRmsErrorVolts) {
        if (!Double.isFinite(maxRmsErrorVolts) || maxRmsErrorVolts <= 0) {
            throw new IllegalArgumentException("A positive fit error limit is required");
        }
        if (samples.size() < 100 || !forward || !reverse) {
            throw new IllegalStateException("Need at least 100 moving samples in both directions");
        }
        int n = gravity == GravityModel.NONE ? 3 : 4;
        double[] scale = new double[n];
        for (Sample s : samples) {
            for (int i = 0; i < n; i++) scale[i] += s.features[i] * s.features[i];
        }
        for (int i = 0; i < n; i++) {
            scale[i] = Math.sqrt(scale[i]);
            if (scale[i] < 1e-8) throw new IllegalStateException("Insufficient excitation for coefficient " + i);
        }
        // Small, column-scaled normal system, with pivoting and a rank check. No default
        // coefficients are substituted if velocity/acceleration/gravity cannot be separated.
        double[][] matrix = new double[n][n + 1];
        for (Sample s : samples) {
            for (int i = 0; i < n; i++) {
                double a = s.features[i] / scale[i];
                for (int j = 0; j < n; j++) matrix[i][j] += a * s.features[j] / scale[j];
                matrix[i][n] += a * s.volts;
            }
        }
        for (int i = 0; i < n; i++) {
            int pivot = i;
            for (int j = i + 1; j < n; j++) {
                if (Math.abs(matrix[j][i]) > Math.abs(matrix[pivot][i])) pivot = j;
            }
            if (Math.abs(matrix[pivot][i]) < 1e-6) {
                throw new IllegalStateException("Ambiguous model: vary speed, acceleration, and arm angle");
            }
            double[] row = matrix[i]; matrix[i] = matrix[pivot]; matrix[pivot] = row;
            double diagonal = matrix[i][i];
            for (int j = i; j <= n; j++) matrix[i][j] /= diagonal;
            for (int j = 0; j < n; j++) {
                if (j == i) continue;
                double multiplier = matrix[j][i];
                for (int k = i; k <= n; k++) matrix[j][k] -= multiplier * matrix[i][k];
            }
        }
        double[] gains = new double[4];
        for (int i = 0; i < n; i++) {
            gains[i] = matrix[i][n] / scale[i];
            if (!Double.isFinite(gains[i])) throw new IllegalStateException("Non-finite fitted coefficient");
        }
        // kV <= 0 means a sign/timing error. kS and kA can legitimately fit slightly negative
        // when the true value is ~0 (low friction; high-reduction mechanisms have tiny kA),
        // so clamp small negatives to zero and let the RMS below judge the clamped model.
        if (gains[1] <= 0 || gains[0] < -0.1 || gains[2] < -0.1) {
            throw new IllegalStateException("Nonphysical fit (kS=" + gains[0] + " kV=" + gains[1] + " kA=" + gains[2] + "): check sensor sign and voltage/sample timing");
        }
        gains[0] = Math.max(0, gains[0]);
        gains[2] = Math.max(0, gains[2]);
        double squaredError = 0;
        for (Sample s : samples) {
            double predicted = 0;
            for (int i = 0; i < n; i++) predicted += s.features[i] * gains[i];
            squaredError += Math.pow(predicted - s.volts, 2);
        }
        double rmsError = Math.sqrt(squaredError / samples.size());
        if (!Double.isFinite(rmsError) || rmsError > maxRmsErrorVolts) {
            throw new IllegalStateException("Feedforward fit RMS error too large: " + rmsError);
        }
        return new Result(gains[0], gains[1], gains[2], gains[3], rmsError, samples.size());
    }
}
