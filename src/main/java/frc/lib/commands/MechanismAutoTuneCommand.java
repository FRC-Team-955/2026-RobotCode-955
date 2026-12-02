package frc.lib.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.lib.control.MechanismAutoTuner;
import frc.lib.devices.motor.Motor;

import java.util.Objects;
import java.util.function.BooleanSupplier;

/**
 * Characterizes a motor using its measured applied voltage, position and velocity. Normal
 * subsystem periodic output must yield to this command. Interlocks must include mechanism
 * clearance/limit checks. Success leaves the motor stopped and gains available for review.
 */
public final class MechanismAutoTuneCommand extends Command {
    private final MechanismAutoTuner tuner;
    private final Motor motor;
    private final BooleanSupplier safeToRun;

    public MechanismAutoTuneCommand(MechanismAutoTuner tuner, Motor motor,
                                    BooleanSupplier safeToRun, Subsystem... requirements) {
        this.tuner = Objects.requireNonNull(tuner);
        this.motor = Objects.requireNonNull(motor);
        this.safeToRun = Objects.requireNonNull(safeToRun);
        addRequirements(requirements);
    }

    @Override
    public void initialize() {
        tuner.start();
        motor.setVoltageRequest(0);
    }

    @Override
    public void execute() {
        if (!motor.isConnected() || motor.isEmergencyStopped() || motor.hasHighTemperature()
                || !safeToRun.getAsBoolean()) {
            tuner.cancel();
            motor.setVoltageRequest(0);
            return;
        }
        motor.setVoltageRequest(tuner.calculate(motor.getPositionRad(), motor.getVelocityRadPerSec(),
                motor.getAppliedVolts(), Timer.getFPGATimestamp()));
    }

    @Override
    public boolean isFinished() { return tuner.isFinished(); }

    @Override
    public void end(boolean interrupted) {
        tuner.cancel();
        motor.setVoltageRequest(0);
    }
}
