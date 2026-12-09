package frc.robot.Subsystems.Superstructure;

/**
 * High-level coordination state for Shelby's intake pivot and rollers so driver buttons and
 * automated launch compression resolve in one priority order without {@code onFalse} command
 * conflicts.
 */
public enum SuperstructureState {
	/** Intake deployed open with rollers off. */
	IDLE,
	/** Driver actively intaking game pieces from the floor. */
	INTAKING,
	/** Driver manually compressing hopper fuel toward the indexer. */
	COMPRESSING,
	/** Automated hopper compression requested by {@code EjectCommand} during an active shot. */
	LAUNCH_COMPRESSING
}
