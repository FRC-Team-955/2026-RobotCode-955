package frc.lib.devices.motor;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.lib.commands.MechanismAutoTuneCommand;
import frc.lib.control.FeedforwardCharacterization.GravityModel;
import frc.lib.control.MechanismAutoTuner;
import frc.lib.control.MechanismAutoTuner.SubsystemType;

import java.util.Objects;
import java.util.Optional;
import java.util.function.BooleanSupplier;

/** Coordinates autotuning with subsystems that write motor outputs in periodicAfterCommands. */
public final class MotorAutoTuneSession {
    private final Motor motor;
    private final SubsystemType type;
    private final GravityModel gravity;
    private final Subsystem requirement = new Subsystem() {};
    private MechanismAutoTuner tuner;
    private boolean active;

    public MotorAutoTuneSession(Motor motor, SubsystemType type, GravityModel gravity) {
        this.motor = Objects.requireNonNull(motor);
        this.type = Objects.requireNonNull(type);
        this.gravity = Objects.requireNonNull(gravity);
    }

    public Command command(MechanismAutoTuner.Config config, BooleanSupplier safeToRun) {
        if (config.subsystemType() != type || config.gravityModel() != gravity) {
            throw new IllegalArgumentException("Autotune config does not match this subsystem's control/gravity model");
        }
        var experiment = new MechanismAutoTuner(config);
        return new MechanismAutoTuneCommand(experiment, motor, safeToRun, requirement)
                .beforeStarting(() -> {
                    tuner = experiment;
                    active = true;
                })
                .finallyDo(interrupted -> active = false);
    }

    /** Normal subsystem motor output must return early while this is true. */
    public boolean isActive() { return active; }

    public Optional<MechanismAutoTuner.Result> getResult() {
        return tuner == null ? Optional.empty() : tuner.getResult();
    }

    /** Explicit application after reviewing a successful fit; use a new NetworkTables name. */
    public void applyResult(String name) {
        if (active) throw new IllegalStateException("Cannot apply gains while characterizing");
        getResult().orElseThrow(() -> new IllegalStateException("No successful autotune result"))
                .applyTo(motor, name);
    }
}
