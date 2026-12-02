package frc.lib.control;

import edu.wpi.first.math.controller.PIDController;
import frc.lib.network.LoggedTunablePIDF;

import java.util.ArrayDeque;
import java.util.Optional;

/**
 * Relay-feedback autotuning for a single, non-wrapping measurement. Positive voltage must
 * increase the measurement. Call {@link #start()} before feeding timestamped samples to
 * {@link #calculate(double, double)}. The return value is the voltage to apply instead of PID.
 *
 * <p>This deliberately oscillates the mechanism. Choose travel limits, relay voltage and a
 * setpoint with room on both sides. Bias voltage should balance gravity or maintain the target
 * velocity. Gains are starting estimates for the operating point, not a stability guarantee.
 * Feedforward is not identified. No gains are applied automatically.
 */
public final class PIDAutoTuner {
    public enum State { IDLE, RUNNING, SUCCEEDED, FAILED, CANCELLED }

    public enum ControlType { PI, PID }

    /** Measurement units must match the controller (radians or radians/sec for Motor). */
    public record Config(
            double setpoint, double relayVolts, double biasVolts, double hysteresis,
            double minMeasurement, double maxMeasurement, double timeoutSeconds,
            ControlType controlType
    ) {
        public Config {
            if (!Double.isFinite(setpoint) || !Double.isFinite(relayVolts)
                    || !Double.isFinite(biasVolts) || !Double.isFinite(hysteresis)
                    || !Double.isFinite(minMeasurement) || !Double.isFinite(maxMeasurement)
                    || !Double.isFinite(timeoutSeconds) || controlType == null
                    || relayVolts <= 0 || Math.abs(biasVolts) + relayVolts > 12
                    || hysteresis <= 0 || timeoutSeconds <= 0
                    || !Double.isFinite(setpoint - hysteresis)
                    || !Double.isFinite(setpoint + hysteresis)
                    || setpoint - hysteresis <= minMeasurement
                    || setpoint + hysteresis >= maxMeasurement) {
                throw new IllegalArgumentException("Invalid relay autotune configuration");
            }
        }
    }

    /** Parallel PID gains, with time in seconds and output in volts. */
    public record Result(double kP, double kI, double kD,
                         double ultimateGain, double periodSeconds, double amplitude) {
        public void applyTo(PIDController controller) {
            controller.setPID(kP, kI, kD);
            controller.reset();
        }

        public LoggedTunablePIDF toLoggedTunablePIDF(String name) {
            return new LoggedTunablePIDF(name).withP(kP).withI(kI).withD(kD);
        }
    }

    private record Cycle(double period, double amplitude) {}

    private static final int SETTLING_CYCLES = 2;
    private static final int REQUIRED_CYCLES = 5;
    private static final double STABILITY_TOLERANCE = 0.20;
    private final Config config;
    private final ArrayDeque<Cycle> cycles = new ArrayDeque<>();
    private State state = State.IDLE;
    private String failureReason = "";
    private Result result;
    private boolean high;
    private double startTime;
    private double previousTime;
    private double risingTime;
    private double minimum;
    private double maximum;
    private int samples;
    private int completedCycles;

    public PIDAutoTuner(Config config) {
        this.config = java.util.Objects.requireNonNull(config);
    }

    /** Clears any previous result and starts a new experiment at the next sample. */
    public void start() {
        state = State.RUNNING;
        failureReason = "";
        result = null;
        cycles.clear();
        startTime = previousTime = risingTime = Double.NaN;
        minimum = Double.POSITIVE_INFINITY;
        maximum = Double.NEGATIVE_INFINITY;
        completedCycles = samples = 0;
    }

    /**
     * Supply a monotonic timestamp in seconds, normally FPGA time. Returns zero in every
     * terminal state, on invalid input, on a travel limit, or on timeout. The caller must
     * actually apply this voltage and must not let another control loop overwrite it.
     */
    public double calculate(double measurement, double timestampSeconds) {
        if (state != State.RUNNING) return 0;
        if (!Double.isFinite(measurement) || !Double.isFinite(timestampSeconds)) {
            return fail("Non-finite sensor value or timestamp");
        }
        if (measurement <= config.minMeasurement || measurement >= config.maxMeasurement) {
            return fail("Measurement reached a travel limit");
        }
        if (Double.isNaN(startTime)) {
            startTime = timestampSeconds;
            high = measurement <= config.setpoint;
        } else if (timestampSeconds <= previousTime) {
            return fail("Timestamps must strictly increase");
        }
        previousTime = timestampSeconds;
        if (timestampSeconds - startTime >= config.timeoutSeconds) {
            return fail("Timed out before stable oscillations were measured");
        }
        minimum = Math.min(minimum, measurement);
        maximum = Math.max(maximum, measurement);
        samples++;

        if (high && measurement >= config.setpoint + config.hysteresis) {
            high = false;
        } else if (!high && measurement <= config.setpoint - config.hysteresis) {
            high = true;
            if (!Double.isNaN(risingTime)) {
                completedCycles++;
                if (completedCycles > SETTLING_CYCLES) {
                    if (samples < 10) return fail("Oscillation is too fast for the sampling rate");
                    cycles.addLast(new Cycle(timestampSeconds - risingTime, (maximum - minimum) / 2));
                    if (cycles.size() > REQUIRED_CYCLES) cycles.removeFirst();
                    if (tryFinish()) return 0;
                }
            }
            risingTime = timestampSeconds;
            minimum = maximum = measurement;
            samples = 0;
        }
        return config.biasVolts + (high ? config.relayVolts : -config.relayVolts);
    }

    private boolean tryFinish() {
        if (cycles.size() < REQUIRED_CYCLES) return false;
        double period = cycles.stream().mapToDouble(Cycle::period).average().orElseThrow();
        double amplitude = cycles.stream().mapToDouble(Cycle::amplitude).average().orElseThrow();
        for (Cycle cycle : cycles) {
            if (Math.abs(cycle.period / period - 1) > STABILITY_TOLERANCE
                    || Math.abs(cycle.amplitude / amplitude - 1) > STABILITY_TOLERANCE) return false;
        }
        // Relay describing function Ku = 4d/(pi*a); Ziegler-Nichols parallel PI/PID.
        // See docs/AutoTuning.md for sources and limitations of hysteresis/finite sampling.
        double ku = 4 * config.relayVolts / (Math.PI * amplitude);
        double kp = (config.controlType == ControlType.PID ? 0.6 : 0.45) * ku;
        double ki = kp / (period * (config.controlType == ControlType.PID ? 0.5 : 1 / 1.2));
        double kd = config.controlType == ControlType.PID ? kp * period / 8 : 0;
        if (!Double.isFinite(ku) || !Double.isFinite(kp) || !Double.isFinite(ki)
                || !Double.isFinite(kd) || amplitude <= 0 || period <= 0) {
            fail("Oscillation produced invalid gains");
            return true;
        }
        result = new Result(kp, ki, kd, ku, period, amplitude);
        state = State.SUCCEEDED;
        return true;
    }

    private double fail(String reason) {
        failureReason = reason;
        state = State.FAILED;
        return 0;
    }

    public void cancel() {
        if (state == State.RUNNING) state = State.CANCELLED;
    }

    public State getState() { return state; }

    public boolean isFinished() { return state != State.IDLE && state != State.RUNNING; }

    public String getFailureReason() { return failureReason; }

    public Optional<Result> getResult() { return Optional.ofNullable(result); }
}
