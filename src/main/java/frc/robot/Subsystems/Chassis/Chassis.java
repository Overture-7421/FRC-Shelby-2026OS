// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Chassis;

import com.overture.lib.subsystems.swerve.ModuleWiring;
import com.overture.lib.subsystems.swerve.SwerveChassis;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import frc.robot.Constants.RobotConstants;

/**
 * Shelby's drivetrain, configured declaratively from CAD facts via {@link SwerveChassisConfig}.
 */
public class Chassis extends SwerveChassis {
	private static final double kDriveGearRatio = 7.03;
	private static final double kTurnGearRatio = 287.0 / 11.0;
	private static final double kWheelDiameterMeters = Units.inchesToMeters(4.0);
	private static final double kTrackXInches = 11.125;
	private static final double kTrackYInches = 10.875;

	public Chassis() {
		super(buildConfig());
		resetHeading();
	}

	private static SwerveChassisConfig buildConfig() {
		return SwerveChassisConfig.builder()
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
				.massKg(68.03886)
				.centerOfMass(new Translation3d(0.0, 0.0, 0.20))
				.currentLimitsAmps(120.0, 60.0)
				.modules(
						new ModuleWiring("Front Left", 4, 3, 12, -0.147705078125),
						new ModuleWiring("Front Right", 8, 7, 11, 0.116943359375),
						new ModuleWiring("Back Left", 2, 1, 9, -0.035888671875),
						new ModuleWiring("Back Right", 6, 5, 10, 0.37744140625))
				.build();
	}
}
