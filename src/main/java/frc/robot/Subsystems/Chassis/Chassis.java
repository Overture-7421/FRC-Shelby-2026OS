// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Chassis;

import com.ctre.phoenix6.signals.InvertedValue;
import com.overture.lib.subsystems.swerve.HeadingController;
import com.overture.lib.subsystems.swerve.SwerveChassis;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig;
import com.overture.lib.subsystems.swerve.SwerveModuleConfig;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import frc.robot.Constants.RobotConstants;
import frc.robot.commands.LaunchConstants;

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
				.headingController(new HeadingController(
						LaunchConstants.HeadingKP,
						LaunchConstants.HeadingKD,
						LaunchConstants.HeadingMaxVelocity,
						Units.degreesToRadians(1.0)))
				.modules(
						module("Front Left", 4, 3, 12, -0.147705078125),
						module("Front Right", 8, 7, 11, 0.116943359375),
						module("Back Left", 2, 1, 9, -0.035888671875),
						module("Back Right", 6, 5, 10, 0.37744140625))
				.build();
	}

	private static SwerveModuleConfig module(
			String name, int driveId, int turnId, int encoderId, double encoderOffset) {
		SwerveModuleConfig config = new SwerveModuleConfig(driveId, turnId);
		config.ModuleName = name;
		config.CanBus = RobotConstants.overCANivore;
		config.EncoderConfig.CanCoderId = encoderId;
		config.EncoderConfig.Offset = encoderOffset;
		config.useFOCDrive = true;
		config.useFOCTurn = true;
		config.DriveMotorConfig.CurrentLimits.SupplyCurrentLowerLimit = 40.0;
		config.DriveMotorConfig.CurrentLimits.SupplyCurrentLimit = 60.0;
		config.DriveMotorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
		config.DriveMotorConfig.CurrentLimits.StatorCurrentLimit = 120.0;
		config.TurnMotorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
		config.TurnMotorConfig.CurrentLimits.SupplyCurrentLimit = 40.0;
		config.TurnMotorConfig.Slot0.withKP(75.0).withKD(0.40).withKS(0.15);
		config.TurnMotorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
		config.DriveMotorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
		return config;
	}
}
