package frc.robot.commands;

import java.util.function.BooleanSupplier;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Subsystems.Indexer.Indexer;
import frc.robot.Subsystems.Indexer.IndexerConstants;
import frc.robot.Subsystems.Intake.Pivot.Pivot;
import frc.robot.Subsystems.Intake.Pivot.PivotConstants;
import frc.robot.Subsystems.Intake.Rollers.Roller;
import frc.robot.Subsystems.Intake.Rollers.RollerConstants;
import frc.robot.Subsystems.Superstructure.Superstructure;

/**
 * Feeds the shooter, but only while the shot is ready. A moment after it starts
 * feeding it also requests hopper compression through {@link Superstructure} (or
 * directly on pivot/roller when constructed without a coordinator in auto).
 */
public class EjectCommand extends Command {
	private final Indexer indexer;
	private final Pivot pivot;
	private final Roller roller;
	private final Superstructure superstructure;

	private final BooleanSupplier readyToEject;
	private final BooleanSupplier intakeInUse;

	// Counts from the moment the indexer starts feeding the shooter
	private final Timer shootingTimer = new Timer();
	private boolean compressing = false;

	/**
	 * Builds the eject command operating directly on pivot and roller (used in autonomous).
	 *
	 * @param indexer      the indexer
	 * @param pivot        the intake pivot
	 * @param roller       the intake rollers
	 * @param readyToEject whether the shot is ready, VisionAlignCmd knows
	 * @param intakeInUse  whether the driver is holding one of the intake buttons
	 */
	public EjectCommand(Indexer indexer, Pivot pivot, Roller roller, BooleanSupplier readyToEject,
			BooleanSupplier intakeInUse) {
		this(indexer, pivot, roller, null, readyToEject, intakeInUse);
	}

	/**
	 * Builds the eject command coordinating hopper compression through {@link Superstructure} so
	 * releasing driver buttons never fights active shot compression.
	 *
	 * @param indexer        the indexer
	 * @param pivot          the intake pivot
	 * @param roller         the intake rollers
	 * @param superstructure optional superstructure coordinator (nullable for autonomous)
	 * @param readyToEject   whether the shot is ready
	 * @param intakeInUse    whether the driver is holding an intake button
	 */
	public EjectCommand(Indexer indexer, Pivot pivot, Roller roller, Superstructure superstructure,
			BooleanSupplier readyToEject, BooleanSupplier intakeInUse) {
		this.indexer = indexer;
		this.pivot = pivot;
		this.roller = roller;
		this.superstructure = superstructure;
		this.readyToEject = readyToEject;
		this.intakeInUse = intakeInUse;

		addRequirements(indexer);
	}

	@Override
	public void initialize() {
		compressing = false;
		if (superstructure != null) {
			superstructure.setLaunchCompressionRequested(false);
		}
		shootingTimer.stop();
		shootingTimer.reset();
	}

	@Override
	public void execute() {
		if (readyToEject.getAsBoolean()) {
			indexer.setTarget(IndexerConstants.shootVoltage);
			shootingTimer.start();

			if (shootingTimer.hasElapsed(0.5)) {
				if (superstructure != null) {
					superstructure.setLaunchCompressionRequested(true);
				} else if (!intakeInUse.getAsBoolean()) {
					pivot.setMotorSlow(PivotConstants.States.Closed);
					roller.setTarget(RollerConstants.CompressingVoltage);
				}
				compressing = true;
			}
		} else {
			shootingTimer.stop();
			shootingTimer.reset();
			openIntake();
		}
	}

	/** Releases launch compression via {@link Superstructure} or directly on pivot/roller. */
	private void openIntake() {
		if (superstructure != null) {
			superstructure.setLaunchCompressionRequested(false);
		} else if (compressing && !intakeInUse.getAsBoolean()) {
			pivot.setMotor(PivotConstants.States.Open);
			roller.setTarget(RollerConstants.OffVoltage);
		}
		compressing = false;
	}

	@Override
	public void end(boolean interrupted) {
		indexer.setTarget(IndexerConstants.OffVoltage);
		openIntake();
	}

	@Override
	public boolean isFinished() {
		return false;
	}
}
