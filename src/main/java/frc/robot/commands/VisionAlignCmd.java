package frc.robot.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import java.util.function.DoubleSupplier;

import com.overture.lib.math.ShotSolution;
import com.overture.lib.math.ShotSolver;
import com.overture.lib.utils.AllianceFlip;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.UtilityFunctions;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Subsystems.Chassis.Chassis;
import frc.robot.Subsystems.Hood.Hood;
import frc.robot.Subsystems.Shooter.Shooter;

/**
 * Aims the chassis, hood, and shooter at the HUB or PASS target using OvertureLib's {@link
 * ShotSolver}, gating launch readiness on physical predicted landing miss radius rather than a
 * stationary speed lock.
 */
public class VisionAlignCmd extends Command {
	private final Shooter shooter;
	private final Hood hood;
	private final Chassis chassis;
	private final LaunchModes launchMode;
	private final DoubleSupplier multiSupplier;
	private final ShotSolver shotSolver;

	private final PassTargetSwitcher passTargetSwitcher = new PassTargetSwitcher(
			LaunchConstants.LeftPass, LaunchConstants.RightPass, LaunchConstants.PassOverlap);

	private boolean readyToLaunch = false;
	private boolean shooterReady = false;

	/**
	 * Builds the aiming and spin-up command for {@code launchMode}.
	 *
	 * @param shooter flywheel subsystem
	 * @param hood adjustable hood subsystem
	 * @param chassis swerve chassis (modified via non-requiring {@code SpeedModifier})
	 * @param launchMode HUB scoring or PASS mode
	 * @param multiSupplier dashboard shooter velocity trim multiplier
	 */
	public VisionAlignCmd(Shooter shooter, Hood hood, Chassis chassis, LaunchModes launchMode,
			DoubleSupplier multiSupplier) {
		this.shooter = shooter;
		this.hood = hood;
		this.chassis = chassis;
		this.launchMode = launchMode;
		this.multiSupplier = multiSupplier;
		this.shotSolver = new ShotSolver(
				launchMode == LaunchModes.PASS
						? LaunchConstants.DistanceToTimeOfFlightForPass
						: LaunchConstants.DistanceToTimeOfFlightForHub,
				LaunchConstants.RobotToShooter,
				LaunchConstants.ShooterSide,
				LaunchConstants.ReleaseLatencySeconds);

		addRequirements(shooter, hood);
	}

	@Override
	public void initialize() {
		readyToLaunch = false;
		shooterReady = false;
	}

	@Override
	public void execute() {
		Pose2d chassisPose = chassis.getEstimatedPose();
		Translation2d realTarget = resolveRealTarget(chassisPose);
		ShotSolution solution = shotSolver.solveFromRobotRelative(
				chassisPose, chassis.getCurrentSpeeds(), chassis.getCurrentAccels(), realTarget);

		double translationScalar = (launchMode == LaunchModes.PASS)
				? LaunchConstants.PassTranslationScalar
				: LaunchConstants.HubTranslationScalar;
		chassis.addSpeedModifier((desired, state) -> {
			desired.vxMetersPerSecond *= translationScalar;
			desired.vyMetersPerSecond *= translationScalar;
			ShotSolution liveSol = shotSolver.solveFromRobotRelative(
					state.pose(), state.measuredSpeeds(), state.measuredAccels(), realTarget);
			if (liveSol.valid()) {
				desired.omegaRadiansPerSecond = chassis.calculateHeadingOmega(
						state, liveSol.aimHeading(), liveSol.aimOmegaRadPerSec(), liveSol.aimAlphaRadPerSec2());
			}
		});

		commandMechanisms(solution);
		evaluateReadiness(chassisPose, solution);
		logSolution(chassisPose, solution);
	}

	/** Resolves the alliance-flipped stationary HUB or PASS target coordinate. */
	private Translation2d resolveRealTarget(Pose2d chassisPose) {
		boolean redAlliance = UtilityFunctions.isRedAlliance();
		Translation2d target = (launchMode == LaunchModes.PASS)
				? passTargetSwitcher.getPassTarget(chassisPose, redAlliance)
				: LaunchConstants.HubPose;
		return redAlliance ? AllianceFlip.flip(target) : target;
	}

	/** Looks up and commands hood angle and flywheel speed from the compensated virtual range. */
	private void commandMechanisms(ShotSolution solution) {
		double range = solution.virtualDistanceMeters();
		double hoodAngle = (launchMode == LaunchModes.PASS)
				? LaunchConstants.DistanceToHoodForPass.get(range)
				: LaunchConstants.DistanceToHoodForHub.get(range);
		double shooterSpeed = (launchMode == LaunchModes.PASS)
				? LaunchConstants.DistanceToShooterForPass.get(range)
				: LaunchConstants.DistanceToShooterForHub.get(range);
		hood.setMotor(Degrees.of(hoodAngle));
		shooter.setMotor(RotationsPerSecond.of(shooterSpeed * multiSupplier.getAsDouble()));
	}

	/** Evaluates shooter/hood readiness and physical predicted-miss gating. */
	private void evaluateReadiness(Pose2d chassisPose, ShotSolution solution) {
		ChassisSpeeds speeds = chassis.getCurrentSpeeds();
		double chassisSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
		shooterReady = shooter.isAtTarget() || (shooterReady && shooter.isNearTarget());
		boolean mechanismsReady = shooterReady && hood.isAtTarget();
		if (launchMode == LaunchModes.PASS) {
			readyToLaunch = mechanismsReady
					&& solution.isWithinMissRadius(chassisPose.getRotation(), LaunchConstants.PassMaxMissRadiusMeters)
					&& chassisSpeed <= LaunchConstants.PassSpeedTolerance.in(MetersPerSecond);
		} else {
			readyToLaunch = mechanismsReady
					&& solution.virtualDistanceMeters() >= LaunchConstants.HubMinimumDistance.in(Meters)
					&& solution.isWithinMissRadius(chassisPose.getRotation(), LaunchConstants.HubMaxMissRadiusMeters)
					&& chassisSpeed <= LaunchConstants.HubSpeedTolerance.in(MetersPerSecond);
		}
	}

	/** Logs virtual target pose, predicted miss radius, and readiness status. */
	private void logSolution(Pose2d chassisPose, ShotSolution solution) {
		Logging.logString("/LaunchCommand/LaunchMode", launchMode.toString(), Logging.Destination.LOG_ONLY);
		Logging.logStruct("/LaunchCommand/VirtualTarget", Pose2d.struct,
				new Pose2d(solution.virtualTargetMeters(), solution.aimHeading()), Logging.Destination.LOG_ONLY);
		Logging.logDouble("/LaunchCommand/PredictedMissMeters",
				solution.predictedMissMeters(chassisPose.getRotation()), "m", Logging.Destination.LOG_ONLY);
		Logging.logBoolean("/LaunchCommand/ReadyToLaunch", readyToLaunch, Logging.Destination.BOTH);
	}

	/**
	 * Returns whether the shot is converged and predicted to land within the target miss radius.
	 *
	 * @return {@code true} when ready for {@link EjectCommand} to feed
	 */
	public boolean isReadyToLaunch() {
		return readyToLaunch;
	}

	@Override
	public void end(boolean interrupted) {
		readyToLaunch = false;
		Logging.logBoolean("/LaunchCommand/ReadyToLaunch", readyToLaunch, Logging.Destination.BOTH);
		shooter.stop();
	}

	@Override
	public boolean isFinished() {
		return false;
	}
}
