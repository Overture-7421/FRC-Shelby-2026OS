package frc.robot.Subsystems.Superstructure;

import com.overture.lib.utils.Logging;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Subsystems.Intake.Pivot.Pivot;
import frc.robot.Subsystems.Intake.Pivot.PivotConstants;
import frc.robot.Subsystems.Intake.Rollers.Roller;
import frc.robot.Subsystems.Intake.Rollers.RollerConstants;
import java.util.Objects;
import java.util.function.BooleanSupplier;

/**
 * Coordinates Shelby's intake pivot and rollers in a single priority-resolved state machine so
 * releasing intake or compress triggers during a shot can never cancel {@code EjectCommand}'s
 * hopper compression.
 */
public final class Superstructure {
	private final Pivot pivot;
	private final Roller roller;

	private boolean launchCompressionRequested = false;
	private SuperstructureState activeState = SuperstructureState.IDLE;

	/**
	 * Constructs the intake/launch superstructure coordinator.
	 *
	 * @param pivot intake pivot subsystem
	 * @param roller intake roller subsystem
	 */
	public Superstructure(Pivot pivot, Roller roller) {
		this.pivot = Objects.requireNonNull(pivot, "pivot");
		this.roller = Objects.requireNonNull(roller, "roller");
	}

	/**
	 * Requests or releases automated hopper compression from {@code EjectCommand} while feeding.
	 *
	 * @param requested {@code true} when an active launch wants the intake closed and compressing
	 */
	public void setLaunchCompressionRequested(boolean requested) {
		this.launchCompressionRequested = requested;
	}

	/**
	 * Returns the currently resolved {@link SuperstructureState} for telemetry and diagnostics.
	 *
	 * @return active superstructure state
	 */
	public SuperstructureState getActiveState() {
		return activeState;
	}

	/**
	 * Builds the continuous teleop intake/compression command requiring {@code pivot} and {@code
	 * roller}, resolving driver intake, driver compress, launch compression, and idle in strict
	 * priority order with zero {@code onFalse} command conflicts.
	 *
	 * @param intakeHeld supplier returning {@code true} while the driver holds the intake trigger
	 * @param compressHeld supplier returning {@code true} while the driver holds manual compress
	 * @return continuous teleop coordination command
	 */
	public Command teleopIntakeCommand(BooleanSupplier intakeHeld, BooleanSupplier compressHeld) {
		Objects.requireNonNull(intakeHeld, "intakeHeld");
		Objects.requireNonNull(compressHeld, "compressHeld");
		return Commands.run(
				() -> applyState(resolveState(intakeHeld.getAsBoolean(), compressHeld.getAsBoolean())),
				pivot,
				roller);
	}

	/** Resolves the highest-priority desired {@link SuperstructureState} from live inputs. */
	private SuperstructureState resolveState(boolean intakeHeld, boolean compressHeld) {
		if (intakeHeld) {
			return SuperstructureState.INTAKING;
		}
		if (compressHeld) {
			return SuperstructureState.COMPRESSING;
		}
		if (launchCompressionRequested) {
			return SuperstructureState.LAUNCH_COMPRESSING;
		}
		return SuperstructureState.IDLE;
	}

	/** Commands pivot and roller targets for {@code state} and logs state transitions. */
	private void applyState(SuperstructureState state) {
		activeState = state;
		switch (state) {
			case INTAKING:
				pivot.setMotor(PivotConstants.States.Open);
				roller.setTarget(RollerConstants.IntakingVoltage);
				break;
			case COMPRESSING:
			case LAUNCH_COMPRESSING:
				pivot.setMotorSlow(PivotConstants.States.Closed);
				roller.setTarget(RollerConstants.CompressingVoltage);
				break;
			case IDLE:
			default:
				pivot.setMotor(PivotConstants.States.Open);
				roller.setTarget(RollerConstants.OffVoltage);
				break;
		}
		Logging.logString("/Superstructure/State", state.name(), Logging.Destination.LOG_ONLY);
	}
}
