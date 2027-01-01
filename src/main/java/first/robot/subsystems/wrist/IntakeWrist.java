package first.robot.subsystems.wrist;

import static org.wpilib.units.Units.Volts;

import first.robot.RobotContainer.Mode;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.sysid.SysIdRoutine;

/**
 * Slapdown intake pivot controlled by one Kraken x60
 */
public class IntakeWrist extends SubsystemBase {
    private WristIO io;
    private WristIOInputsAutoLogged inputs = new WristIOInputsAutoLogged();
    private final String key = "IntakeWrist";
    private static IntakeWrist instance;
    public SysIdRoutine sysId;

    @AutoLogOutput(key = key + "/isDown")
    public boolean isDown;

    @AutoLogOutput(key = key + "/isStowed")
    private boolean isStowed = true;

    @AutoLogOutput(key = key + "/isDeployed")
    private boolean isDeployed = false;

    @AutoLogOutput
    private double positionSetpointRot = WristConstants.stowedPositionRotations;

    public double getPositionSetpointRot() {
        return positionSetpointRot;
    }

    public static IntakeWrist getInstance() {
        if (instance == null) {
            instance = new IntakeWrist(Mode.REAL);
        }
        return instance;
    }

    public static IntakeWrist getInstance(Mode mode) {
        if (instance == null) {
            instance = new IntakeWrist(mode);
        }
        return instance;
    }

    private IntakeWrist(Mode mode) {
        switch (mode) {
            case REAL:
                io = new WristIOTalonFX();
                break;
            case SIM:
                io = new WristIOSim();
                break;
            default:
                io = new WristIO() {
                };
                break;
        }

        // Unused (we tuned the feedforward manually)
        sysId = new SysIdRoutine(
                new SysIdRoutine.Config(
                        null,
                        null,
                        null,
                        (state) -> Logger.recordOutput(key + "/SysIdState", state.toString())),
                new SysIdRoutine.Mechanism((voltage) -> runVoltage(voltage.in(Volts)), null, this));
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs(key, inputs);

        isStowed = Math.abs(inputs.wristPositionRot
                - WristConstants.stowedPositionRotations) <= WristConstants.stowToleranceRotations;

        isDeployed = Math.abs(inputs.wristPositionRot
                - WristConstants.deployedPositionRotations) <= WristConstants.deployToleranceRotations;
    }

    public boolean isDeployed() {
        return isDeployed;
    }

    public boolean isStowed() {
        return isStowed;
    }

    public double getPositionRot() {
        return inputs.wristPositionRot;
    }

    public void runVoltage(double volts) {
        io.runVoltage(volts);
    }

    public void goToPosition(double rotations) {
        positionSetpointRot = rotations;
        io.goToPosition(rotations);
    }

    public void resetPosition(double rotations) {
        io.resetPosition(rotations);
    }
}
