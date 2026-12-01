// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import com.overture.lib.gamepads.OverXboxController;
import com.overture.lib.math.Utils;
import com.overture.lib.utils.Logging;
import com.overture.lib.utils.UtilityFunctions;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.Units;
import org.wpilib.command2.Command;
import frc.robot.Subsystems.Chassis.Chassis;

/**
 * Translates driver joystick inputs into field-relative chassis velocity intent.
 *
 * <p>No hand-tuned teleop acceleration or deceleration caps live here: {@link Chassis} handles
 * COM weight transfer, tire traction, and battery-sag current budgeting identically in teleop and
 * autonomous.
 */
public class DriveCommand extends Command {
	private static final double kTranslationDeadband = 0.11;
	private static final double kTranslationExpo = 0.2;
	private static final double kMinRotationRadPerSec = Units.rotationsToRadians(0.6);

	private final Chassis chassis;
	private final OverXboxController gamepad;
	private int allianceMulti = 1;

	public DriveCommand(Chassis chassis, OverXboxController gamepad) {
		this.chassis = chassis;
		this.gamepad = gamepad;
		addRequirements(chassis);
	}

	@Override
	public void initialize() {
		allianceMulti = UtilityFunctions.isRedAlliance() ? -1 : 1;
	}

	@Override
	public void execute() {
		double stickX = allianceMulti * -gamepad.getLeftY();
		double stickY = allianceMulti * -gamepad.getLeftX();
		double stickMagnitude = Math.min(1.0, Math.hypot(stickX, stickY));
		double shapedMagnitude = Utils.applyAxisFilter(stickMagnitude, kTranslationDeadband, kTranslationExpo);
		double stickScale = stickMagnitude > 0.0
				? shapedMagnitude / Math.hypot(stickX, stickY) * chassis.getMaxModuleSpeed()
				: 0.0;

		double vx = stickX * stickScale;
		double vy = stickY * stickScale;

		double rotationSpeedRadPerSec = Units
				.rotationsToRadians(Utils.applyAxisFilter(gamepad.getRightX(), 0.06, 0.3) * -1.0);

		double freeRotation = Math.max(0.0, chassis.getMaxModuleSpeed() - Math.hypot(vx, vy))
				/ chassis.getDriveBaseRadius();
		double rotationLimit = Math.max(freeRotation, kMinRotationRadPerSec);
		rotationSpeedRadPerSec = Math.clamp(rotationSpeedRadPerSec, -rotationLimit, rotationLimit);

		Logging.logDouble("/DriveCommand/RotationSpeed",
				Units.radiansToRotations(rotationSpeedRadPerSec), "rps", Logging.Destination.LOG_ONLY);

		ChassisVelocities robotRelative = new ChassisVelocities(vx, vy, rotationSpeedRadPerSec)
				.toRobotRelative(chassis.getEstimatedPose().getRotation());
		chassis.setTargetSpeeds(robotRelative);
	}

	@Override
	public boolean isFinished() {
		return false;
	}
}
