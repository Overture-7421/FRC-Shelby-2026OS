// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import com.overture.lib.gamepads.OverXboxController;
import com.overture.lib.math.Utils;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.UtilityFunctions;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Subsystems.Chassis.Chassis;

/**
 * Translates driver joystick inputs into angular-rate phase-compensated field-relative chassis
 * velocity intent.
 */
public class DriveCommand extends Command {
	private static final double kTranslationDeadband = 0.11;
	private static final double kTranslationExpo = 0.2;
	private static final double kMaxRotationRadPerSec = Units.rotationsToRadians(1.5);

	private final Chassis chassis;
	private final OverXboxController gamepad;

	/**
	 * Creates the default field-relative teleop drive command.
	 *
	 * @param chassis swerve drivetrain subsystem
	 * @param gamepad driver Xbox controller
	 */
	public DriveCommand(Chassis chassis, OverXboxController gamepad) {
		this.chassis = chassis;
		this.gamepad = gamepad;
		addRequirements(chassis);
	}

	@Override
	public void execute() {
		int allianceMulti = UtilityFunctions.isRedAlliance() ? -1 : 1;
		double stickX = allianceMulti * -gamepad.getLeftY();
		double stickY = allianceMulti * -gamepad.getLeftX();
		double stickMagnitude = Math.min(1.0, Math.hypot(stickX, stickY));
		double shapedMagnitude = Utils.applyAxisFilter(stickMagnitude, kTranslationDeadband, kTranslationExpo);
		double stickScale = stickMagnitude > 0.0
				? shapedMagnitude / Math.hypot(stickX, stickY) * chassis.getMaxModuleSpeed()
				: 0.0;

		double vx = stickX * stickScale;
		double vy = stickY * stickScale;

		double rotationSpeedRadPerSec = Utils.applyAxisFilter(gamepad.getRightX(), 0.06, 0.3)
				* -kMaxRotationRadPerSec;

		Logging.logDouble("/DriveCommand/RotationSpeed",
				Units.radiansToRotations(rotationSpeedRadPerSec), "rps", Logging.Destination.LOG_ONLY);

		ChassisSpeeds robotRelative =
				chassis.fieldToRobotRelative(new ChassisSpeeds(vx, vy, rotationSpeedRadPerSec));
		chassis.setTargetSpeeds(robotRelative);
	}

	@Override
	public boolean isFinished() {
		return false;
	}
}
