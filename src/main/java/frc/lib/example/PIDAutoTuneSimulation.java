package frc.lib.example;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.lib.control.FeedforwardCharacterization.GravityModel;
import frc.lib.control.MechanismAutoTuner;
import frc.lib.control.MechanismAutoTuner.SubsystemType;
import org.littletonrobotics.junction.Logger;

/** Three independent physics demos, published by the normal simulation loop to AdvantageScope. */
public final class PIDAutoTuneSimulation {
    private final Scenario[] scenarios = {
            new Scenario(SubsystemType.VELOCITY_ROLLER, GravityModel.NONE),
            new Scenario(SubsystemType.PROFILED_SERVO, GravityModel.ARM_COSINE),
            new Scenario(SubsystemType.LOOKAHEAD_SERVO, GravityModel.ARM_COSINE)
    };
    private double cycleStart = Double.NaN;

    public PIDAutoTuneSimulation() {
        if (RobotBase.isReal()) throw new IllegalStateException("This demo is simulation only");
    }

    public void periodic() {
        double now = Timer.getFPGATimestamp();
        if (Double.isNaN(cycleStart) || now - cycleStart >= 45) {
            cycleStart = now;
            for (Scenario scenario : scenarios) scenario.restart();
        }
        for (Scenario scenario : scenarios) {
            // Physics steps use the nominal loop period, including during a robot loop overrun.
            scenario.step();
            scenario.log();
        }
    }

    /** Also used by automated tests so they exercise the same demo and control topologies. */
    public static final class Scenario {
        public static final double DT = 0.02;
        public static final double TRUE_KS = 0.18;
        public static final double TRUE_KG = 0.9;
        public static final double GEARING = 50;
        public static final double INERTIA = 4;
        private final SubsystemType type;
        private final GravityModel gravity;
        private final DCMotorSim motor;
        private final MechanismAutoTuner tuner;
        private final PIDController positionPID = new PIDController(0, 0, 0, DT);
        private final PIDController velocityPID = new PIDController(0, 0, 0, DT);
        private final TrapezoidProfile profile = new TrapezoidProfile(new TrapezoidProfile.Constraints(0.6, 1));
        private TrapezoidProfile.State reference = new TrapezoidProfile.State();
        private TrapezoidProfile.State lookahead = new TrapezoidProfile.State();
        private double previousGoal = Double.NaN;
        private double previousTargetVelocity;
        private double volts;
        private double target;
        private double elapsed;
        private double trackingStart;
        private double error;
        private boolean applied;
        private String phase;

        public Scenario(SubsystemType type, GravityModel gravity) {
            this.type = type;
            this.gravity = gravity;
            var gearbox = DCMotor.getNEO(1);
            motor = new DCMotorSim(LinearSystemId.createDCMotorSystem(gearbox, INERTIA, GEARING), gearbox);
            tuner = new MechanismAutoTuner(new MechanismAutoTuner.Config(type, gravity,
                    type == SubsystemType.VELOCITY_ROLLER ? -1000 : -1.6,
                    type == SubsystemType.VELOCITY_ROLLER ? 1000 : 1.6,
                    15, 1.2, gravity == GravityModel.NONE ? 0 : 0.7,
                    18, DT, 4, 0.15));
            restart();
        }

        public void restart() {
            motor.setState(0, 0);
            tuner.start();
            positionPID.setPID(0, 0, 0);
            velocityPID.setPID(0, 0, 0);
            positionPID.reset();
            velocityPID.reset();
            volts = target = elapsed = error = previousTargetVelocity = 0;
            previousGoal = Double.NaN;
            reference = new TrapezoidProfile.State();
            lookahead = new TrapezoidProfile.State();
            applied = false;
        }

        public void step() {
            double position = motor.getAngularPositionRad();
            double velocity = motor.getAngularVelocityRadPerSec();
            if (elapsed < 3) {
                phase = "WAITING";
                // The simulated arm starts held, before characterization begins.
                volts = gravity == GravityModel.NONE ? 0 : TRUE_KG * gravity.factor(position);
            } else if (!tuner.isFinished()) {
                phase = "CHARACTERIZING S/V/A/G";
                volts = tuner.calculate(position, velocity, volts, elapsed);
            } else if (tuner.getState() == MechanismAutoTuner.State.SUCCEEDED) {
                if (!applied) {
                    var result = tuner.getResult().orElseThrow();
                    result.positionGains().ifPresent(g -> positionPID.setPID(g.kP(), g.kI(), g.kD()));
                    result.velocityGains().ifPresent(g -> velocityPID.setPID(g.kP(), g.kI(), g.kD()));
                    positionPID.reset();
                    velocityPID.reset();
                    reference = new TrapezoidProfile.State(position, velocity);
                    lookahead = new TrapezoidProfile.State(position, velocity);
                    trackingStart = elapsed;
                    previousTargetVelocity = velocity;
                    applied = true;
                }
                phase = "TRACKING WITH AUTOTUNED PID/S/V/A/G";
                double goal = ((int) ((elapsed - trackingStart) / 6)) % 2 == 0 ? 0.45 : -0.45;
                double referenceVelocity;
                double referenceAcceleration;
                if (type == SubsystemType.VELOCITY_ROLLER) {
                    target = goal * 2;
                    referenceVelocity = MathUtil.clamp(target, previousTargetVelocity - DT,
                            previousTargetVelocity + DT);
                    target = referenceVelocity;
                    referenceAcceleration = (referenceVelocity - previousTargetVelocity) / DT;
                } else {
                    double previousProfileVelocity = reference.velocity;
                    reference = profile.calculate(DT, reference, new TrapezoidProfile.State(goal, 0));
                    if (goal != previousGoal) lookahead = profile.calculate(0.15, lookahead,
                            new TrapezoidProfile.State(goal, 0));
                    double previousLookaheadVelocity = lookahead.velocity;
                    lookahead = profile.calculate(DT, lookahead, new TrapezoidProfile.State(goal, 0));
                    var state = type == SubsystemType.LOOKAHEAD_SERVO ? lookahead : reference;
                    target = state.position;
                    referenceVelocity = state.velocity;
                    referenceAcceleration = (referenceVelocity - (type == SubsystemType.LOOKAHEAD_SERVO
                            ? previousLookaheadVelocity : previousProfileVelocity)) / DT;
                    previousGoal = goal;
                }
                var ff = tuner.getResult().orElseThrow().feedforward();
                // Match Motor: position slots use error sign for S; velocity slots use target velocity.
                double frictionSign = type == SubsystemType.LOOKAHEAD_SERVO
                        ? Math.signum(target - position) : Math.signum(referenceVelocity);
                volts = ff.kS() * frictionSign + ff.kV() * referenceVelocity
                        + ff.kA() * referenceAcceleration + ff.kG() * gravity.factor(position);
                if (type != SubsystemType.VELOCITY_ROLLER) volts += positionPID.calculate(position, target);
                if (type != SubsystemType.LOOKAHEAD_SERVO) volts += velocityPID.calculate(velocity, referenceVelocity);
                volts = MathUtil.clamp(volts, -12, 12);
                previousTargetVelocity = referenceVelocity;
                error = target - (type == SubsystemType.VELOCITY_ROLLER ? velocity : position);
            } else {
                phase = "FAILED: " + tuner.getFailureReason();
                volts = 0;
            }
            // The plant has friction and gravity, but the tuner receives only measurements.
            // No true plant constants are passed into the identification algorithm.
            double gravityVolts = gravity == GravityModel.NONE ? 0 : TRUE_KG * gravity.factor(position);
            double netVolts = volts - gravityVolts;
            double frictionSign = Math.abs(velocity) > 0.01 ? Math.signum(velocity) : Math.signum(netVolts);
            double frictionVolts = Math.abs(velocity) > 0.01 ? TRUE_KS * frictionSign
                    : Math.copySign(Math.min(TRUE_KS, Math.abs(netVolts)), netVolts);
            motor.setInputVoltage(netVolts - frictionVolts);
            motor.update(DT);
            elapsed += DT;
        }

        private void log() {
            String key = "PIDAutoTune/" + type + "/";
            Logger.recordOutput(key + "Phase", phase);
            Logger.recordOutput(key + "PositionRad", motor.getAngularPositionRad());
            Logger.recordOutput(key + "VelocityRadPerSec", motor.getAngularVelocityRadPerSec());
            Logger.recordOutput(key + "Setpoint", target);
            Logger.recordOutput(key + "Voltage", volts);
            Logger.recordOutput(key + "Error", error);
            var result = tuner.getResult();
            Logger.recordOutput(key + "kS", result.map(r -> r.feedforward().kS()).orElse(0.0));
            Logger.recordOutput(key + "kV", result.map(r -> r.feedforward().kV()).orElse(0.0));
            Logger.recordOutput(key + "kA", result.map(r -> r.feedforward().kA()).orElse(0.0));
            Logger.recordOutput(key + "kG", result.map(r -> r.feedforward().kG()).orElse(0.0));
            Logger.recordOutput(key + "FitRmsVolts", result.map(r -> r.feedforward().rmsErrorVolts()).orElse(0.0));
            Logger.recordOutput(key + "Position/kP", positionPID.getP());
            Logger.recordOutput(key + "Position/kI", positionPID.getI());
            Logger.recordOutput(key + "Position/kD", positionPID.getD());
            Logger.recordOutput(key + "Velocity/kP", velocityPID.getP());
            Logger.recordOutput(key + "Velocity/kI", velocityPID.getI());
            Logger.recordOutput(key + "Velocity/kD", velocityPID.getD());
        }

        public MechanismAutoTuner getTuner() { return tuner; }
        public double getError() { return error; }
        public double getPosition() { return motor.getAngularPositionRad(); }
        public double getVelocity() { return motor.getAngularVelocityRadPerSec(); }
        public boolean isTracking() { return applied; }
    }
}
