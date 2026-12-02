package frc.robot.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.overture.lib.math.ChassisAccels;
import com.overture.lib.math.TargetingWhileMoving;
import com.overture.lib.utils.AllianceFlip;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.UtilityFunctions;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Subsystems.Chassis.Chassis;
import frc.robot.Subsystems.Hood.Hood;
import frc.robot.Subsystems.Shooter.Shooter;
import java.util.function.DoubleSupplier;

public class VisionAlignCmd extends Command {
	private final Shooter shooter;
	private final Hood hood;
	private final Chassis chassis;
	private final LaunchModes launchMode;
	private final DoubleSupplier multiSupplier;

	private final TargetingWhileMoving targetWhileMoving = new TargetingWhileMoving(
			LaunchConstants.DistanceToTimeOfFlightForPass, 0.01);

	private final PassTargetSwitcher passTargetSwitcher = new PassTargetSwitcher(
			LaunchConstants.LeftPass, LaunchConstants.RightPass, LaunchConstants.PassOverlap);

	private double chassisError = 0.0;
	private boolean readyToLaunch = false;
	private boolean shooterReady = false;

	public VisionAlignCmd(Shooter shooter, Hood hood, Chassis chassis, LaunchModes launchMode,
			DoubleSupplier multiSupplier) {
		this.shooter = shooter;
		this.hood = hood;
		this.chassis = chassis;
		this.launchMode = launchMode;
		this.multiSupplier = multiSupplier;

		// The chassis is not a requirement: DriveCommand or BLine keeps driving, and our
		// per-loop SpeedModifier layers heading-lock + translation scaling cleanly on top.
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
		boolean redAlliance = UtilityFunctions.isRedAlliance();
		Translation2d targetCoords = (launchMode == LaunchModes.PASS)
				? passTargetSwitcher.getPassTarget(chassisPose, redAlliance)
				: LaunchConstants.HubPose;
		if (redAlliance) {
			targetCoords = AllianceFlip.flip(targetCoords);
		}

		Translation2d movingGoalLocation = targetCoords;
		double targetOmegaFF = 0.0;
		if (launchMode == LaunchModes.PASS) {
			targetWhileMoving.setTargetLocation(targetCoords);
			ChassisSpeeds speed = ChassisSpeeds.fromRobotRelativeSpeeds(
					chassis.getCurrentSpeeds(), chassisPose.getRotation());
			ChassisAccels accel = ChassisAccels.fromRobotRelativeAccels(
					chassis.getCurrentAccels(), chassisPose.getRotation());
			movingGoalLocation = targetWhileMoving.getMovingTarget(chassisPose, speed, accel);
			targetOmegaFF = TargetingWhileMoving.getFieldAimRate(
					chassisPose.getTranslation(), speed, movingGoalLocation);
		}

		Translation2d delta = movingGoalLocation.minus(chassisPose.getTranslation());
		final Rotation2d targetAngle = (delta.getNorm() > 1e-6 ? delta.getAngle() : Rotation2d.kZero)
				.plus(LaunchConstants.ShooterSide);
		final double omegaFF = targetOmegaFF;
		final double translationScalar = (launchMode == LaunchModes.PASS)
				? LaunchConstants.PassTranslationScalar
				: LaunchConstants.HubTranslationScalar;

		chassis.addSpeedModifier((desired, state) -> {
			desired.vxMetersPerSecond *= translationScalar;
			desired.vyMetersPerSecond *= translationScalar;
			desired.omegaRadiansPerSecond = chassis.calculateHeadingOmega(state, targetAngle, omegaFF);
		});

		double distanceToTarget = chassisPose.getTranslation().getDistance(movingGoalLocation);
		double hoodAngle = (launchMode == LaunchModes.PASS)
				? LaunchConstants.DistanceToHoodForPass.get(distanceToTarget)
				: LaunchConstants.DistanceToHoodForHub.get(distanceToTarget);
		double shooterSpeed = (launchMode == LaunchModes.PASS)
				? LaunchConstants.DistanceToShooterForPass.get(distanceToTarget)
				: LaunchConstants.DistanceToShooterForHub.get(distanceToTarget);

		double multi = multiSupplier.getAsDouble();
		hood.setMotor(Degrees.of(hoodAngle));
		shooter.setMotor(RotationsPerSecond.of(shooterSpeed * multi));

		chassisError = Math.abs(targetAngle.minus(chassisPose.getRotation()).getDegrees());
		ChassisSpeeds currentSpeeds = chassis.getCurrentSpeeds();
		double chassisSpeed = Math.hypot(currentSpeeds.vxMetersPerSecond, currentSpeeds.vyMetersPerSecond);

		shooterReady = shooter.isAtTarget() || (shooterReady && shooter.isNearTarget());
		boolean shotConditions = shooterReady && hood.isAtTarget();
		if (launchMode == LaunchModes.PASS) {
			readyToLaunch = shotConditions
					&& chassisError < LaunchConstants.PassChassisTolerance.in(Degrees)
					&& chassisSpeed <= LaunchConstants.PassSpeedTolerance.in(MetersPerSecond);
		} else {
			readyToLaunch = shotConditions
					&& distanceToTarget >= LaunchConstants.HubMinimumDistance.in(Meters)
					&& chassisError < LaunchConstants.HubChassisTolerance.in(Degrees)
					&& chassisSpeed <= LaunchConstants.HubSpeedTolerance.in(MetersPerSecond);
		}

		SmartDashboard.putString("LaunchCommand/LaunchMode", launchMode.toString());
		SmartDashboard.putBoolean("LaunchCommand/ReadyToLaunch", readyToLaunch);
		Logging.logString("/LaunchCommand/LaunchMode", launchMode.toString(), Logging.Destination.LOG_ONLY);
		Logging.logBoolean("/LaunchCommand/ReadyToLaunch", readyToLaunch, Logging.Destination.LOG_ONLY);
	}

	public boolean isReadyToLaunch() {
		return readyToLaunch;
	}

	@Override
	public void end(boolean interrupted) {
		readyToLaunch = false;
		SmartDashboard.putBoolean("LaunchCommand/ReadyToLaunch", readyToLaunch);
		Logging.logBoolean("/LaunchCommand/ReadyToLaunch", readyToLaunch, Logging.Destination.LOG_ONLY);
		shooter.stop();
	}
}
