package frc.lib.control;

import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import frc.lib.control.FeedforwardCharacterization.GravityModel;
import frc.lib.devices.motor.Motor;
import frc.lib.network.LoggedTunablePIDF;

import java.util.ArrayList;
import java.util.Objects;
import java.util.Optional;

/**
 * Characterizes S/V/A/G using bounded bidirectional voltage excitation, then calculates
 * model-based feedback gains for the selected control topology. No motor gains are changed
 * until the caller explicitly applies a successful result. Units are volts, radians, seconds.
 */
public final class MechanismAutoTuner {
    public enum SubsystemType { VELOCITY_ROLLER, PROFILED_SERVO, LOOKAHEAD_SERVO }
    public enum State { IDLE, CHARACTERIZING, SUCCEEDED, FAILED, CANCELLED }

    /**
     * Bias is an approximate holding voltage, not a known kG. Excitation adds/subtracts up to
     * excitationVolts. Limits bound measured motion; allow room for inertia inside hard stops.
     * Bandwidth is a desired natural frequency, not an identified coefficient.
     */
    public record Config(SubsystemType subsystemType, GravityModel gravityModel,
                         double minPositionRad, double maxPositionRad, double maxVelocityRadPerSec,
                         double excitationVolts, double biasVolts, double durationSeconds,
                         double samplePeriodSeconds, double bandwidthRadPerSec, double maxFitErrorVolts) {
        public Config {
            Objects.requireNonNull(subsystemType);
            Objects.requireNonNull(gravityModel);
            for (double value : new double[]{minPositionRad, maxPositionRad, maxVelocityRadPerSec,
                    excitationVolts, biasVolts, durationSeconds, samplePeriodSeconds,
                    bandwidthRadPerSec, maxFitErrorVolts}) {
                if (!Double.isFinite(value)) throw new IllegalArgumentException("Config must be finite");
            }
            if (minPositionRad >= maxPositionRad || !Double.isFinite(maxPositionRad - minPositionRad)
                    || maxVelocityRadPerSec <= 0 || excitationVolts <= 0
                    || Math.abs(biasVolts) + excitationVolts > 12 || durationSeconds < 4
                    || samplePeriodSeconds <= 0 || durationSeconds / samplePeriodSeconds > 9000
                    || bandwidthRadPerSec <= 0
                    // Only PROFILED_SERVO closes its position loop on the RIO at samplePeriod;
                    // the other topologies run in the motor controller's 1 kHz onboard loop.
                    || (subsystemType == SubsystemType.PROFILED_SERVO
                        && bandwidthRadPerSec * samplePeriodSeconds > 0.2)
                    || bandwidthRadPerSec > 100
                    || maxFitErrorVolts <= 0
                    || (subsystemType == SubsystemType.VELOCITY_ROLLER && gravityModel != GravityModel.NONE)) {
                throw new IllegalArgumentException("Invalid mechanism autotune configuration");
            }
        }
    }

    public record Gains(double kP, double kI, double kD, double kS, double kV, double kA, double kG) {
        public LoggedTunablePIDF toLoggedTunablePIDF(String name, GravityModel gravity, boolean velocityLoop) {
            return toLoggedTunablePIDF(name, gravity, velocityLoop, false);
        }

        /**
         * sparkSlot: these P/I/D are loaded into a Spark MAX slot, which takes duty cycle and
         * 1 ms loop units (applySpark passes them through raw). S/V/A/G stay in volts.
         * https://docs.revrobotics.com/revlib/spark/closed-loop/units
         */
        public LoggedTunablePIDF toLoggedTunablePIDF(String name, GravityModel gravity, boolean velocityLoop,
                                                     boolean sparkSlot) {
            double p = sparkSlot ? kP / 12 : kP;
            double i = sparkSlot ? kI / 12000 : kI;
            double d = sparkSlot ? kD * 1000 / 12 : kD;
            return new LoggedTunablePIDF(name).withP(p).withI(i).withD(d)
                    .withS(kS, velocityLoop ? StaticFeedforwardSignValue.UseVelocitySign
                            : StaticFeedforwardSignValue.UseClosedLoopSign)
                    .withV(kV).withA(kA)
                    .withG(kG, gravity == GravityModel.ARM_COSINE
                            ? GravityTypeValue.Arm_Cosine : GravityTypeValue.Elevator_Static);
        }
    }

    public record Result(SubsystemType subsystemType, GravityModel gravityModel,
                         FeedforwardCharacterization.Result feedforward,
                         Optional<Gains> positionGains, Optional<Gains> velocityGains,
                         double velocityLagSeconds) {
        /** Use a fresh tunable name so retained NetworkTables values cannot override the fit. */
        public void applyTo(Motor motor, String name) {
            boolean spark = motor.usesSparkDutyCycleGains();
            // PROFILED_SERVO position gains run in Motor's RIO-side PIDController (volts), not a Spark slot.
            positionGains.ifPresent(g -> motor.withPositionGains(g.toLoggedTunablePIDF(name + "/Position",
                    gravityModel, false, spark && subsystemType != SubsystemType.PROFILED_SERVO)));
            velocityGains.ifPresent(g -> motor.withVelocityGains(
                    g.toLoggedTunablePIDF(name + "/Velocity", gravityModel, true, spark)));
        }
    }

    private final Config config;
    // Raw samples; the fit is done at the end so sensor lag can be searched for.
    private final ArrayList<double[]> samples = new ArrayList<>();
    /** Spark MAX velocity lags ~2-3 loops (filtering + CAN); search up to this many samples. */
    private static final int MAX_VELOCITY_LAG_SAMPLES = 5;
    private State state = State.IDLE;
    private String failureReason = "";
    private Result result;
    private double startTime = Double.NaN;
    private double previousTime;
    private double direction;

    public MechanismAutoTuner(Config config) {
        this.config = Objects.requireNonNull(config);
    }

    public void start() {
        samples.clear();
        state = State.CHARACTERIZING;
        result = null;
        failureReason = "";
        startTime = Double.NaN;
    }

    /** Applied volts describe the PRECEDING interval. Return value requests the NEXT interval. */
    public double calculate(double positionRad, double velocityRadPerSec,
                            double appliedVolts, double timestampSeconds) {
        if (state != State.CHARACTERIZING) return 0;
        for (double value : new double[]{positionRad, velocityRadPerSec, appliedVolts, timestampSeconds}) {
            if (!Double.isFinite(value)) return fail("Non-finite sensor input");
        }
        if (positionRad <= config.minPositionRad || positionRad >= config.maxPositionRad
                || Math.abs(velocityRadPerSec) >= config.maxVelocityRadPerSec) {
            return fail("Travel or velocity limit reached");
        }
        double span = config.maxPositionRad - config.minPositionRad;
        double center = config.minPositionRad + span / 2;
        if (Double.isNaN(startTime)) {
            startTime = timestampSeconds;
            direction = positionRad > center ? -1 : 1;
        } else {
            double dt = timestampSeconds - previousTime;
            if (dt < config.samplePeriodSeconds * 0.5 || dt > config.samplePeriodSeconds * 2) {
                return fail("Sample interval outside configured range");
            }
        }
        samples.add(new double[]{timestampSeconds, positionRad, velocityRadPerSec, appliedVolts});
        previousTime = timestampSeconds;
        double elapsed = timestampSeconds - startTime;
        if (elapsed >= config.durationSeconds) {
            try {
                result = fitWithLagSearch();
                state = State.SUCCEEDED;
            } catch (IllegalStateException e) {
                return fail(e.getMessage());
            }
            return 0;
        }
        if (config.subsystemType == SubsystemType.VELOCITY_ROLLER) {
            direction = ((int) (elapsed / 2)) % 2 == 0 ? 1 : -1;
        } else {
            // Reverse well inside the configured travel range to leave braking distance.
            if (positionRad >= center + span * 0.2) direction = -1;
            if (positionRad <= center - span * 0.2) direction = 1;
        }
        double magnitude = config.excitationVolts * (0.65 + 0.35 * Math.sin(elapsed * 3.7));
        return config.biasVolts + direction * magnitude;
    }

    /**
     * Fits once per candidate velocity lag (velocity sample k+lag describes the state at k)
     * and keeps the lowest-error fit. Without this, a lagged velocity reading is absorbed
     * into an inflated kA and deflated kV.
     */
    private Result fitWithLagSearch() {
        FeedforwardCharacterization.Result best = null;
        int bestLag = 0;
        String lastError = "No samples";
        for (int lag = 0; lag <= MAX_VELOCITY_LAG_SAMPLES; lag++) {
            var fit = new FeedforwardCharacterization(config.gravityModel);
            for (int k = 1; k + lag < samples.size(); k++) {
                double[] prev = samples.get(k - 1), cur = samples.get(k);
                fit.addInterval(prev[1], samples.get(k - 1 + lag)[2], cur[1], samples.get(k + lag)[2],
                        cur[3], cur[0] - prev[0]);
            }
            try {
                var candidate = fit.fit(Double.MAX_VALUE);
                if (best == null || candidate.rmsErrorVolts() < best.rmsErrorVolts()) {
                    best = candidate;
                    bestLag = lag;
                }
            } catch (IllegalStateException e) {
                lastError = e.getMessage();
            }
        }
        if (best == null) throw new IllegalStateException(lastError);
        if (best.rmsErrorVolts() > config.maxFitErrorVolts) {
            throw new IllegalStateException("Feedforward fit RMS error too large: " + best.rmsErrorVolts());
        }
        return calculateGains(config, best, bestLag * config.samplePeriodSeconds);
    }

    private static Result calculateGains(Config c, FeedforwardCharacterization.Result ff, double lagSeconds) {
        double w = c.bandwidthRadPerSec;
        double damping = 0.9;
        double slowPole = w / 5;
        double p, i, d;
        Optional<Gains> position = Optional.empty();
        Optional<Gains> velocity = Optional.empty();
        if (c.subsystemType == SubsystemType.VELOCITY_ROLLER) {
            // kA*s^2 + (kV+kP)*s + kI = kA*(s^2 + 2*zeta*w*s + w^2).
            p = 2 * damping * w * ff.kA() - ff.kV();
            if (p >= 0) {
                i = ff.kA() * w * w;
            } else {
                // Back-EMF (kV) alone is more damping than the target. kA*w^2 would give a
                // uselessly slow integrator; kI = kV*w puts the dominant pole near w instead.
                p = 0;
                i = ff.kV() * w;
            }
            velocity = Optional.of(withFeedforward(p, i, 0, ff));
        } else {
            // Desired characteristic polynomial: (s + slowPole)*(s^2 + 2*zeta*w*s + w^2).
            d = ff.kA() * (2 * damping * w + slowPole) - ff.kV();
            if (d >= 0) {
                p = ff.kA() * (w * w + 2 * damping * w * slowPole);
                i = ff.kA() * w * w * slowPole;
            } else {
                // High-reduction mechanisms: kV dominates and kA is tiny, so the kA-based
                // gains above collapse to ~0. Treat the plant as kV*s (kA pole is far away):
                // kV*s + kP = kV*(s + w). No kI: identified kS/kG already cancel the steady
                // offsets, and an integrator winds up on every voltage-saturated move
                // (measured in sim on the Hood: 1.8 s settling with kI vs 0.2 s without).
                d = 0;
                p = ff.kV() * w;
                i = 0;
            }
            if (c.subsystemType == SubsystemType.PROFILED_SERVO) {
                // Motor.setMotionProfileRequest adds position PI volts to velocity P + FF.
                position = Optional.of(new Gains(p, i, 0, 0, 0, 0, 0));
                velocity = Optional.of(withFeedforward(d, 0, 0, ff));
            } else {
                position = Optional.of(withFeedforward(p, i, d, ff));
            }
        }
        return new Result(c.subsystemType, c.gravityModel, ff, position, velocity, lagSeconds);
    }

    private static Gains withFeedforward(double p, double i, double d,
                                         FeedforwardCharacterization.Result ff) {
        return new Gains(p, i, d, ff.kS(), ff.kV(), ff.kA(), ff.kG());
    }

    private double fail(String reason) {
        failureReason = reason;
        state = State.FAILED;
        result = null;
        return 0;
    }

    public void cancel() { if (state == State.CHARACTERIZING) state = State.CANCELLED; }
    public State getState() { return state; }
    public boolean isFinished() { return state != State.IDLE && state != State.CHARACTERIZING; }
    public String getFailureReason() { return failureReason; }
    public Optional<Result> getResult() { return Optional.ofNullable(result); }
}
