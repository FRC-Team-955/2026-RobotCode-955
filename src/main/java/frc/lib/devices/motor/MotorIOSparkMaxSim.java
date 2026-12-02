package frc.lib.devices.motor;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.ClosedLoopSlot;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.SimManager;

public class MotorIOSparkMaxSim extends MotorIOSparkMax {
    private final SparkMaxSim sparkSim;
    private final MechanismSim mechanismSim;

    public MotorIOSparkMaxSim(CtrlSparkMaxConfig config, double initialPositionRad, MechanismSim.Builder mechanismSimBuilder) {
        super(SimManager.getNewCANId(), config, initialPositionRad);

        // A single neo is usually not correct, but it's good enough for sim
        DCMotor motor = DCMotor.getNEO(1);
        sparkSim = new SparkMaxSim(spark, motor);

        mechanismSim = mechanismSimBuilder.build(motor, initialPositionRad, config.getGearRatio());
    }

    @Override
    public void updateInputs(MotorIOInputsAutoLogged inputs) {
        mechanismSim.update(sparkSim);

        super.updateInputs(inputs);
    }

    @Override
    public void setEncoderPosition(double positionRad) {
        mechanismSim.setMechanismPositionRad.accept(positionRad);

        super.setEncoderPosition(positionRad);
    }

    @Override
    public void setPositionRequest(double setpointRad, double arbitraryFeedforwardVolts) {
        // REVLib sim evaluates kCos as cos(position * kCosRatio), treating the result as radians.
        // REV docs say kCosRatio converts to mechanism *rotations* (so real firmware is assumed to
        // apply 2π). Correct the sim so it matches: measured on the Hood sim, the uncorrected
        // term over-compensates gravity by kG*(cos(pos/2π) - cos(pos)), ~0.6° high at 38°.
        var ff = spark.configAccessor.closedLoop.feedForward;
        double kCos = ff.getkCos(ClosedLoopSlot.kSlot0);
        double scaled = spark.getEncoder().getPosition() * ff.getkCosRatio(ClosedLoopSlot.kSlot0);
        double fix = kCos * (Math.cos(2 * Math.PI * scaled) - Math.cos(scaled));

        super.setPositionRequest(setpointRad, arbitraryFeedforwardVolts + fix);
    }

    @Override
    public void setVelocityRequest(double setpointRadPerSec, double arbitraryFeedforwardVolts) {
        // REVLib doesn't include kV when simulating. This is a bug with REVLib.
        // To work around the bug, just calculate the kV term ourselves.
        // See also https://github.com/REVrobotics/REV-Software-Binaries/issues/29
        double ffkV = setpointRadPerSec * spark.configAccessor.closedLoop.feedForward.getkV(ClosedLoopSlot.kSlot1);

        super.setVelocityRequest(setpointRadPerSec, arbitraryFeedforwardVolts + ffkV);
    }
}
