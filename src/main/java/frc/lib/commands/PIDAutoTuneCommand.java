package frc.lib.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.lib.control.PIDAutoTuner;

import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

/**
 * Runs a relay experiment while owning the supplied subsystem requirements. The subsystem
 * must yield control of its motor to this command, including in periodicAfterCommands.
 * The interlock should check connectivity, emergency stop, and mechanism-specific conditions.
 * Completion, interruption, and a failed interlock all command zero volts.
 */
public final class PIDAutoTuneCommand extends Command {
    private final PIDAutoTuner tuner;
    private final DoubleSupplier measurement;
    private final DoubleConsumer voltage;
    private final BooleanSupplier safeToRun;

    public PIDAutoTuneCommand(PIDAutoTuner tuner, DoubleSupplier measurement,
                              DoubleConsumer voltage, BooleanSupplier safeToRun,
                              Subsystem... requirements) {
        this.tuner = Objects.requireNonNull(tuner);
        this.measurement = Objects.requireNonNull(measurement);
        this.voltage = Objects.requireNonNull(voltage);
        this.safeToRun = Objects.requireNonNull(safeToRun);
        addRequirements(requirements);
    }

    @Override
    public void initialize() {
        tuner.start();
        voltage.accept(0);
    }

    @Override
    public void execute() {
        if (!safeToRun.getAsBoolean()) {
            tuner.cancel();
            voltage.accept(0);
            return;
        }
        voltage.accept(tuner.calculate(measurement.getAsDouble(), Timer.getFPGATimestamp()));
    }

    @Override
    public boolean isFinished() {
        return tuner.isFinished();
    }

    @Override
    public void end(boolean interrupted) {
        tuner.cancel();
        voltage.accept(0);
    }
}
