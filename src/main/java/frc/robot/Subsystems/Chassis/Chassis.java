// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Chassis;


import com.overture.lib.subsystems.swerve.FieldCorridor;
import com.overture.lib.subsystems.swerve.ModuleWiring;
import com.overture.lib.subsystems.swerve.SwerveChassis;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.PowerDistribution;
import frc.robot.Constants.RobotConstants;
import java.util.List;
import java.util.function.DoubleSupplier;

/**
 * Shelby's SDS MK5n R1 drivetrain, configured declaratively from CAD facts via {@link
 * SwerveChassisConfig}, with REV PDH energy budgeting, trench corridor assists, and
 * intake-position-aware center of mass.
 */
public class Chassis extends SwerveChassis {
	private static final double kDriveGearRatio = 7.03;
	private static final double kTurnGearRatio = 287.0 / 11.0;
	// SDS MK5n R1 first-stage spur ratio is 54/12 = 4.5 (verify sign on blocks against Tuner X).
	private static final double kCouplingGearRatio = 54.0 / 12.0;
	private static final double kWheelDiameterMeters = Units.inchesToMeters(4.0);
	private static final double kTrackXInches = 11.125;
	private static final double kTrackYInches = 10.875;
	private static final double kMainBreakerRatingAmps = 120.0;
	private static final double kIntakeOpenDegrees = 120.0;
	private static final double kFieldLengthM = 16.541;
	private static final double kFieldWidthM = 8.069;

	/**
	 * Constructs Shelby's chassis wired to the REV {@link PowerDistribution} hub and a dynamic
	 * center-of-mass supplier driven by intake pivot angle.
	 *
	 * @param powerDistribution robot PDH for whole-robot breaker thermal accounting (nullable)
	 * @param pivotAngleDegreesSupplier supplier returning intake pivot angle in degrees
	 */
	public Chassis(PowerDistribution powerDistribution, DoubleSupplier pivotAngleDegreesSupplier) {
		super(buildConfig(powerDistribution, pivotAngleDegreesSupplier));
		resetHeading();
	}

	/** Constructs Shelby's chassis with a fixed nominal COM and no external PDH (for tests). */
	public Chassis() {
		this(null, () -> 0.0);
	}

	/** Returns the four REBUILT 2026 trench corridors (Blue & Red, left & right). */
	public static List<FieldCorridor> trenchCorridors() {
		FieldCorridor blueRight =
				FieldCorridor.between(
						new Translation2d(4.02, 0.65), new Translation2d(5.23, 0.65), 0.55, 0.45, 2.8);
		FieldCorridor blueLeft = blueRight.mirroredAcrossWidth(kFieldWidthM);
		return List.of(
				blueRight,
				blueLeft,
				blueRight.rotated180(kFieldLengthM, kFieldWidthM),
				blueLeft.rotated180(kFieldLengthM, kFieldWidthM));
	}

	/** Shifts robot COM slightly forward and lower as the front intake deploys. */
	private static Translation3d computeDynamicCom(double pivotAngleDegrees) {
		double deployedFraction = MathUtil.clamp(pivotAngleDegrees / kIntakeOpenDegrees, 0.0, 1.0);
		return new Translation3d(0.035 * deployedFraction, 0.0, 0.22 - 0.02 * deployedFraction);
	}

	/** Builds the declarative {@link SwerveChassisConfig} for Shelby's MK5n R1 drivetrain. */
	private static SwerveChassisConfig buildConfig(
			PowerDistribution powerDistribution, DoubleSupplier pivotAngleDegreesSupplier) {
		SwerveChassisConfig.Builder builder = SwerveChassisConfig.builder()
				.canBus(RobotConstants.overCANivore)
				.pigeonId(13)
				.moduleGeometryMeters(
						Units.inchesToMeters(2.0 * kTrackXInches),
						Units.inchesToMeters(2.0 * kTrackYInches))
				.drivetrain(
						DCMotor.getKrakenX60Foc(1),
						DCMotor.getKrakenX44Foc(1),
						kDriveGearRatio,
						kTurnGearRatio,
						kWheelDiameterMeters)
				.couplingGearRatio(kCouplingGearRatio)
				.massKg(68.03886)
				.centerOfMass(() -> computeDynamicCom(pivotAngleDegreesSupplier.getAsDouble()))
				.currentLimitsAmps(120.0, 60.0)
				.mainBreakerRatingAmps(kMainBreakerRatingAmps)
				.modules(
						new ModuleWiring("Front Left", 4, 3, 12, -0.147705078125),
						new ModuleWiring("Front Right", 8, 7, 11, 0.116943359375),
						new ModuleWiring("Back Left", 2, 1, 9, -0.035888671875),
						new ModuleWiring("Back Right", 6, 5, 10, 0.37744140625));
		if (powerDistribution != null) {
			builder.powerDistribution(powerDistribution);
		}
		return builder.build();
	}
}
