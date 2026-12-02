package frc.lib.example;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.Util;
import frc.lib.devices.motor.MechanismSim;
import frc.lib.devices.motor.Motor;
import frc.lib.devices.motor.MotorAutoTuneSession;
import frc.lib.control.MechanismAutoTuner;
import frc.lib.control.MechanismAutoTuner.SubsystemType;
import frc.lib.control.FeedforwardCharacterization.GravityModel;
import frc.lib.network.LoggedTunableNumber;
import frc.lib.network.LoggedTunablePIDF;
import frc.lib.subsystem.Periodic;
import frc.robot.BuildConstants;
import frc.robot.Constants;
import frc.robot.OperatorDashboard;
import lombok.Getter;
import lombok.RequiredArgsConstructor;
import lombok.Setter;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import java.util.function.DoubleSupplier;

public class ExampleVelocityRollerSubsystem implements Periodic {
    private static final double velocityToleranceRadPerSec = Units.rotationsPerMinuteToRadiansPerSecond(10);
    // Example reference ramp; choose a limit appropriate for the actual roller and load.
    private static final double maxAccelerationRadPerSecSquared = 100;
    private double velocitySetpointRadPerSec;

    private static final LoggedTunableNumber rollRPM = new LoggedTunableNumber("ExampleVelocityRollerSubsystem/Goal/RollRPM", 100);

    private static final OperatorDashboard operatorDashboard = OperatorDashboard.get();

    private final Motor motor = Motor
            .createTalonFX(
                    "ExampleVelocityRollerSubsystem",
                    -1,
                    true,
                    new TalonFXConfiguration()
                            .withMotorOutput(new MotorOutputConfigs()
                                    .withNeutralMode(NeutralModeValue.Coast)
                                    .withInverted(InvertedValue.CounterClockwise_Positive))
                            .withCurrentLimits(new CurrentLimitsConfigs()
                                    .withStatorCurrentLimit(90)
                                    .withSupplyCurrentLimit(50))
                            .withFeedback(new FeedbackConfigs()
                                    .withSensorToMechanismRatio(5)),
                    0.0,
                    MechanismSim.roller(0.01)
            )
            .withVelocityGains(switch (BuildConstants.mode) {
                case REAL, REPLAY -> new LoggedTunablePIDF("ExampleVelocityRollerSubsystem/Gains")
                        .withV(0.1);
                case SIM -> new LoggedTunablePIDF("ExampleVelocityRollerSubsystem/Gains")
                        .withV(1.0);
            });

    private final MotorAutoTuneSession autoTuneSession = new MotorAutoTuneSession(
            motor, SubsystemType.VELOCITY_ROLLER, GravityModel.NONE);

    @RequiredArgsConstructor
    public enum Goal {
        IDLE(() -> 0),
        ROLL(() -> Units.rotationsPerMinuteToRadiansPerSecond(rollRPM.get())),
        ;

        /** Should be constant for every loop cycle */
        private final DoubleSupplier setpointRadPerSec;
    }

    @Setter
    @Getter
    private Goal goal = Goal.IDLE;

    private static ExampleVelocityRollerSubsystem instance;

    public static synchronized ExampleVelocityRollerSubsystem get() {
        if (instance == null) {
            instance = new ExampleVelocityRollerSubsystem();
        }

        return instance;
    }

    private ExampleVelocityRollerSubsystem() {
        if (instance != null) {
            Util.error("Duplicate ExampleVelocityRollerSubsystem created");
        }
    }

    @Override
    public void periodicBeforeCommands() {
        // Apply network inputs
        if (!motor.isEmergencyStopped() && operatorDashboard.coastOverride.hasChanged()) {
            motor.setNeutralMode(operatorDashboard.coastOverride.get() ? NeutralModeValue.Coast : NeutralModeValue.Brake);
        }
    }

    @Override
    public void periodicAfterCommands() {
        if (autoTuneSession.isActive()) {
            velocitySetpointRadPerSec = motor.getVelocityRadPerSec();
            return;
        }

        Logger.recordOutput("ExampleVelocityRollerSubsystem/Goal", goal);
        if (DriverStation.isDisabled() || goal == Goal.IDLE) {
            motor.setVoltageRequest(0);
            velocitySetpointRadPerSec = 0;
        } else {
            double previousVelocity = velocitySetpointRadPerSec;
            double maxChange = maxAccelerationRadPerSecSquared * Constants.loopPeriod;
            velocitySetpointRadPerSec = MathUtil.clamp(goal.setpointRadPerSec.getAsDouble(),
                    previousVelocity - maxChange, previousVelocity + maxChange);
            motor.setVelocityRequest(velocitySetpointRadPerSec,
                    (velocitySetpointRadPerSec - previousVelocity) / Constants.loopPeriod);
            if (BuildConstants.isSimOrReplay) {
                Logger.recordOutput("ExampleVelocityRollerSubsystem/SetpointRadPerSec", velocitySetpointRadPerSec);
            }
        }
    }

    @AutoLogOutput(key = "ExampleVelocityRollerSubsystem/AtGoal")
    public boolean atGoal() {
        return Math.abs(motor.getVelocityRadPerSec() - goal.setpointRadPerSec.getAsDouble()) <= velocityToleranceRadPerSec;
    }

    /** Schedule this command with a mechanism-specific voltage, travel and speed envelope. */
    public Command autoTune(MechanismAutoTuner.Config config) {
        return autoTuneSession.command(config, () -> !operatorDashboard.coastOverride.get());
    }

    public java.util.Optional<MechanismAutoTuner.Result> getAutoTuneResult() {
        return autoTuneSession.getResult();
    }

    public void applyAutoTuneResult(String freshTunableName) {
        autoTuneSession.applyResult(freshTunableName);
    }

    public Command waitUntilAtGoal() {
        return Commands.waitUntil(this::atGoal);
    }
}
