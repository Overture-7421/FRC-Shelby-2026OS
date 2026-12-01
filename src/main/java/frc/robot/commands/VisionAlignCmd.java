package frc.robot.commands;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;

import java.util.function.DoubleSupplier;

import com.overture.lib.math.ChassisAccels;
import com.overture.lib.math.TargetingWhileMoving;
import com.overture.lib.subsystems.swerve.HeadingSpeedsHelper;
import com.overture.lib.subsystems.swerve.SpeedsHelper;
import com.overture.lib.utils.AllianceFlip;
import com.overture.lib.utils.UtilityFunctions;

import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
// import org.wpilib.networktables.NetworkTableInstance;
// import org.wpilib.networktables.StructPublisher;
import com.overture.lib.utils.Logging;
import org.wpilib.command2.Command;
import frc.robot.Subsystems.Chassis.Chassis;
import frc.robot.Subsystems.Hood.Hood;
import frc.robot.Subsystems.Shooter.Shooter;

/**
 * Points the chassis at the target and gets the shooter and the hood ready for
 * it, for as long as it runs. It is our VisionAlignCmd doing what 2910's
 * superstructure does while scoring or passing: same tables, same conditions to
 * call the shot ready.
 *
 * <p>
 * It does not feed the shooter. EjectCommand does, asking isReadyToLaunch().
 */
public class VisionAlignCmd extends Command {
	private final Shooter shooter;
	private final Hood hood;
	private final Chassis chassis;
	private final LaunchModes launchMode;

	private final DoubleSupplier multiSupplier;

	// Gains in LaunchConstants
	private final ProfiledPIDController headingController = LaunchConstants.newHeadingController();
	private final HeadingSpeedsHelper headingSpeedsHelper;


	private final SpeedsHelper alignSpeedsHelper;
	private double translationScalar = 1.0;

	private final TargetingWhileMoving targetWhileMoving = new TargetingWhileMoving(
			LaunchConstants.DistanceToTimeOfFlightForPass, 0.01);

	private final PassTargetSwitcher passTargetSwitcher = new PassTargetSwitcher(
			LaunchConstants.LeftPass, LaunchConstants.RightPass, LaunchConstants.PassOverlap);

	private double chassisError = 0.0;
	private boolean readyToLaunch = false;
	// The shooter gate latches: tight band to start feeding, wider band to keep going
	private boolean shooterReady = false;

	// private final StructPublisher<Translation2d> targetPublisher = NetworkTableInstance.getDefault()
			// .getStructTopic("SmartDashboard/MovingTarget", Translation2d.struct).publish();

	/**
	 * Builds the align command.
	 *
	 * @param shooter       the shooter
	 * @param hood          the hood
	 * @param chassis       the drivetrain
	 * @param launchMode    whether this is a hub shot or a pass. Each launch
	 *                      button builds its own
	 * @param multiSupplier multiplier for the shooter velocity
	 */
	public VisionAlignCmd(Shooter shooter, Hood hood, Chassis chassis, LaunchModes launchMode,
			DoubleSupplier multiSupplier) {
		this.shooter = shooter;
		this.hood = hood;
		this.chassis = chassis;
		this.launchMode = launchMode;
		this.multiSupplier = multiSupplier;

		headingSpeedsHelper = new HeadingSpeedsHelper(headingController, chassis);
		alignSpeedsHelper = new SpeedsHelper() {
			@Override
			public void alterSpeed(ChassisVelocities inputSpeed) {
				inputSpeed.vx *= translationScalar;
				inputSpeed.vy *= translationScalar;
				headingSpeedsHelper.alterSpeed(inputSpeed);
			}

			@Override
			public void initialize() {
				headingSpeedsHelper.initialize();
			}
		};

		// The chassis is not a requirement, DriveCommand keeps moving the robot
		addRequirements(shooter, hood);
	}

	@Override
	public void initialize() {
		readyToLaunch = false;
		shooterReady = false;

		chassis.enableSpeedHelper(alignSpeedsHelper);
	}

	@Override
	public void execute() {
		Pose2d chassisPose = chassis.getEstimatedPose();
		boolean redAlliance = UtilityFunctions.isRedAlliance();
		Translation2d targetCoords;

		if (launchMode == LaunchModes.PASS) {
			targetCoords = passTargetSwitcher.getPassTarget(chassisPose, redAlliance);
		} else {
			targetCoords = LaunchConstants.HubPose;
		}
		if (redAlliance) {
			targetCoords = AllianceFlip.flip(targetCoords);
		}

		// Passes are thrown on the move, so they aim at where the target will seem
		// to be once the fuel lands. The hub is shot at standing still
		Translation2d movingGoalLocation = targetCoords;
		if (launchMode == LaunchModes.PASS) {
			targetWhileMoving.setTargetLocation(targetCoords);

			ChassisVelocities speed = chassis.getCurrentSpeeds().toFieldRelative(chassisPose.getRotation());
			ChassisAccels accel = ChassisAccels.fromRobotRelativeAccels(chassis.getCurrentAccels(),
					chassisPose.getRotation());
			movingGoalLocation = targetWhileMoving.getMovingTarget(chassisPose, speed, accel);
		}

		// The shooter is at the back of the robot
		Rotation2d targetAngle = movingGoalLocation.minus(chassisPose.getTranslation()).getAngle()
				.orElse(Rotation2d.ZERO)
				.plus(LaunchConstants.ShooterSide);
		headingSpeedsHelper.setTargetAngle(targetAngle);

		double distanceToTarget = chassisPose.getTranslation().getDistance(movingGoalLocation);
		// Dashboard.putNumber("LaunchCommand/DistanceTarget", distanceToTarget);

		double hoodAngle;
		double shooterSpeed;

		if (launchMode == LaunchModes.PASS) {
			hoodAngle = LaunchConstants.DistanceToHoodForPass.get(distanceToTarget);
			shooterSpeed = LaunchConstants.DistanceToShooterForPass.get(distanceToTarget);
			translationScalar = LaunchConstants.PassTranslationScalar;
		} else {
			hoodAngle = LaunchConstants.DistanceToHoodForHub.get(distanceToTarget);
			shooterSpeed = LaunchConstants.DistanceToShooterForHub.get(distanceToTarget);
			translationScalar = LaunchConstants.HubTranslationScalar;
		}

		double multi = multiSupplier.getAsDouble();
		hood.setMotor(Degrees.of(hoodAngle));
		shooter.setMotor(RotationsPerSecond.of(shooterSpeed * multi));
		Logging.logString("/LaunchCommand/LaunchMode", launchMode.toString(), Logging.Destination.LOG_ONLY);
		// Dashboard.putNumber("LaunchCommand/ShooterMulti", multi);

		chassisError = Math.abs(targetAngle.minus(chassisPose.getRotation()).getDegrees());

		ChassisVelocities currentSpeeds = chassis.getCurrentSpeeds();
		double chassisSpeed = Math.hypot(currentSpeeds.vx, currentSpeeds.vy);

		// Once the wheel was at speed, a dip from fuel going through does not stop the
		// feed unless it falls out of the wider band
		shooterReady = shooter.isAtTarget() || (shooterReady && shooter.isNearTarget());
		boolean shotConditions = shooterReady && hood.isAtTarget();
		boolean check;

		if (launchMode == LaunchModes.PASS) {
			check = shotConditions
					&& chassisError < LaunchConstants.PassChassisTolerance.in(Degrees)
					&& chassisSpeed <= LaunchConstants.PassSpeedTolerance.in(MetersPerSecond);
		} else {
			check = shotConditions
					&& distanceToTarget >= LaunchConstants.HubMinimumDistance.in(Meters)
					&& chassisError < LaunchConstants.HubChassisTolerance.in(Degrees)
					&& chassisSpeed <= LaunchConstants.HubSpeedTolerance.in(MetersPerSecond);
		}

		readyToLaunch = check;

		// Dashboard.putNumber("LaunchCommand/ChassisError", chassisError);
		// Dashboard.putBoolean("LaunchCommand/ShotConditions", shotConditions);
		Logging.logBoolean("/LaunchCommand/ReadyToLaunch", readyToLaunch, Logging.Destination.BOTH);
		// targetPublisher.set(movingGoalLocation);
	}

	/**
	 * Whether everything is in place for the indexer to feed the shooter.
	 *
	 * @return true while the shot is ready
	 */
	public boolean isReadyToLaunch() {
		return readyToLaunch;
	}

	@Override
	public void end(boolean interrupted) {
		readyToLaunch = false;
		Logging.logBoolean("/LaunchCommand/ReadyToLaunch", readyToLaunch, Logging.Destination.BOTH);
		shooter.stop();

		chassis.disableSpeedHelper();
	}

	@Override
	public boolean isFinished() {
		return false;
	}
}
