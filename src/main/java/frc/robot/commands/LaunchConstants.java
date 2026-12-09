package frc.robot.commands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;

import com.overture.lib.math.InterpolatingTable;
import com.overture.lib.utils.AllianceFlip;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;

/**
 * Where the robot launches to and with what. Every number here is 2910's, taken
 * from their shooter and passing tables and from the tolerances of their
 * superstructure. The tables get re-measured on our robot.
 */
public final class LaunchConstants {
	private LaunchConstants() {
	}

	// Blue alliance coordinates, flip them for red
	public static final Translation2d HubPose = new Translation2d(4.626, 4.035);
	public static final Translation2d RightPass = new Translation2d(4.0, 2.0);
	public static final Translation2d LeftPass = AllianceFlip.mirrorLeftRight(RightPass);

	// The pass target changes side when the robot crosses the middle of the field
	// by this much, so it does not swap while driving near the midline
	public static final double FieldMidline = AllianceFlip.getFieldWidth() / 2.0;
	public static final double PassOverlap = 1.0;

	private static final double ShooterPassOffset = -4;
	private static final double HoodPassOffset = 2;

	private static final double HoodShootOffset = 1;

	// Distance to the hub in meters -> shooter velocity in rps. Measured on the
	// robot, Oct 12
	public static final InterpolatingTable DistanceToShooterForHub = new InterpolatingTable(
			1.3, 22.0,
			1.5, 24.0,
			2.0, 25.0,
			2.5, 26.0,
			3.0, 27.0,
			3.5, 27.0,
			4.0, 28.0,
			4.5, 29.0,
			5.0, 29.0);

	// Distance to the hub in meters -> hood angle in degrees. Measured on the
	// robot, Oct 12
	public static final InterpolatingTable DistanceToHoodForHub = new InterpolatingTable(
			1.3, 0.0 + HoodShootOffset,
			1.5, 0.0 + HoodShootOffset,
			2.0, 0.0 + HoodShootOffset,
			2.5, 5.0 + HoodShootOffset,
			3.0, 7.0 + HoodShootOffset,
			3.5, 12.0 + HoodShootOffset,
			4.0, 20.0 + HoodShootOffset,
			4.5, 22.0 + HoodShootOffset,
			5.0, 25.0 + HoodShootOffset);

	// Distance to the pass target in meters -> shooter velocity in rps. Measured on
	// the robot, Oct 12
	public static final InterpolatingTable DistanceToShooterForPass = new InterpolatingTable(
			2.0, 23.0 + ShooterPassOffset,
			5.0, 30.0 + ShooterPassOffset,
			10.0, 35.0 + ShooterPassOffset);

	// Distance to the pass target in meters -> hood angle in degrees. Measured on
	// the robot, Oct 12, at the same distances as the pass speed table
	public static final InterpolatingTable DistanceToHoodForPass = new InterpolatingTable(
			2.0, 30.0 + HoodPassOffset,
			5.0, 33.0 + HoodPassOffset,
			10.0, 37.0 + HoodPassOffset);

	// Distance to the pass target in meters -> seconds the fuel spends in the air.
	public static final InterpolatingTable DistanceToTimeOfFlightForPass = new InterpolatingTable(
			0.5, 0.5,
			6.0, 0.83,
			10.0, 1.1);

	// Distance to the hub in meters -> seconds the fuel spends in the air.
	public static final InterpolatingTable DistanceToTimeOfFlightForHub = new InterpolatingTable(
			1.3, 0.42,
			2.5, 0.55,
			3.5, 0.68,
			5.0, 0.85);

	// Rear shooter exit point in the robot frame (+X forward, +Y left), in meters.
	public static final Translation2d RobotToShooter = new Translation2d(-0.30, 0.0);

	// Feeder + command loop release latency lookahead, in seconds.
	public static final double ReleaseLatencySeconds = 0.03;

	// Physical predicted-miss radius gates replacing the fixed standing-still hub gate.
	public static final double HubMaxMissRadiusMeters = 0.28;
	public static final double PassMaxMissRadiusMeters = 0.65;

	// What has to be true before the indexer is allowed to feed the shooter
	public static final Angle HubChassisTolerance = Degrees.of(4.0);
	public static final LinearVelocity HubSpeedTolerance = MetersPerSecond.of(1.5);
	public static final Distance HubMinimumDistance = Meters.of(1.5);

	public static final Angle PassChassisTolerance = Degrees.of(5.0);
	public static final LinearVelocity PassSpeedTolerance = MetersPerSecond.of(2.5);

	// How much of the driver's translation gets through while the chassis aligns
	public static final double HubTranslationScalar = 1.0;
	public static final double PassTranslationScalar = 0.3;

	// The shooter is at the back of the robot, the intake is the front (+x). Aiming
	// means pointing the back at the target, so the heading target gets this added
	public static final Rotation2d ShooterSide = Rotation2d.fromDegrees(180.0);

	public static Translation2d getHubPose() {
		return AllianceFlip.flipIfRed(HubPose);
	}
}
