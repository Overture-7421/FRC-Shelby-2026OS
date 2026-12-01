// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import com.overture.lib.gamepads.OverXboxController;
import com.overture.lib.math.Utils;
import com.overture.lib.utils.UtilityFunctions;
import org.wpilib.math.util.MathSharedStore;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.Units;
import com.overture.lib.utils.Logging;
import org.wpilib.command2.Command;
import frc.robot.Subsystems.Chassis.Chassis;

public class DriveCommand extends Command {
	private final Chassis chassis;
	private final OverXboxController gamepad;

	/**
	 * How fast the robot may speed up or change direction, in m/s per second. This
	 * is what pulls current from the battery: speeding up took half the drive's
	 * charge and most of its time at the supply limit, Oct 31 logs. 6 was the
	 * value before.
	 */
	private static final double kTranslationAccelLimit = 4.5;

	/**
	 * How fast the robot may slow down, in m/s per second. Braking takes energy out
	 * rather than putting it in, so it can be quicker without costing battery; past
	 * about 11 the tires slide instead.
	 */
	private static final double kTranslationDecelLimit = 11.0;

	private static final double kTranslationDeadband = 0.11;
	private static final double kTranslationExpo = 0.2;

	private static final double kMinRotationRadPerSec = Units.rotationsToRadians(0.6);

	private double limitedVx = 0.0;
	private double limitedVy = 0.0;
	private double lastTimestamp = 0.0;

	private int allianceMulti = 1;
	private final double slowMulti = 1.0;

	private final boolean useTeleopAccelCaps;

	/**
	 * Builds the drive command.
	 *
	 * @param chassis the drivetrain
	 * @param gamepad the driver's controller
	 */
	public DriveCommand(Chassis chassis, OverXboxController gamepad) {
		this.chassis = chassis;
		this.gamepad = gamepad;
		String v = Chassis.activeVariant();
		this.useTeleopAccelCaps = v.equals("v1") || v.equals("v4_caps");

		addRequirements(chassis);
	}

	@Override
	public void initialize() {
		allianceMulti = UtilityFunctions.isRedAlliance() ? -1 : 1;

		// Start the limit from how the robot is actually moving, so taking over from an
		// auto or another command does not jump or brake to a stop
		ChassisVelocities current = chassis.getCurrentSpeeds()
				.toFieldRelative(chassis.getEstimatedPose().getRotation());
		limitedVx = current.vx;
		limitedVy = current.vy;
		lastTimestamp = MathSharedStore.getTimestamp();
	}

	@Override
	public void execute() {
		// Both sticks shaped as one vector: the deadband and the expo act on how far
		// the
		// stick is pushed, and the direction is kept exactly as the stick points.
		// Shaping
		// each axis on its own made the deadband a square that cut small diagonal
		// moves,
		// and bent the direction, since the curve changes the ratio between the axes.
		double stickX = allianceMulti * -gamepad.getLeftY();
		double stickY = allianceMulti * -gamepad.getLeftX();
		double stickMagnitude = Math.min(1.0, Math.hypot(stickX, stickY));
		double shapedMagnitude = Utils.applyAxisFilter(stickMagnitude, kTranslationDeadband, kTranslationExpo);
		double stickScale = stickMagnitude > 0.0
				? shapedMagnitude / Math.hypot(stickX, stickY) * chassis.getMaxModuleSpeed() * slowMulti
				: 0.0;

		if (useTeleopAccelCaps) {
			limitTranslation(stickX * stickScale, stickY * stickScale);
		} else {
			limitedVx = stickX * stickScale;
			limitedVy = stickY * stickScale;
		}

		double rotationSpeedRadPerSec = Units
				.rotationsToRadians(Utils.applyAxisFilter(gamepad.getRightX(), 0.06, 0.3) * -1.0);

		// Translation keeps priority. Spinning adds ω times the drive base radius to
		// every module's speed, and once a module would pass its maximum the chassis
		// scales the whole request down, so spinning at speed used to slow the robot.
		// Rotation only gets the module speed translation leaves free, with a floor
		double translationSpeed = Math.hypot(limitedVx, limitedVy);
		double freeRotation = Math.max(0.0, chassis.getMaxModuleSpeed() - translationSpeed)
				/ chassis.getDriveBaseRadius();
		double rotationLimit = Math.max(freeRotation, kMinRotationRadPerSec);
		rotationSpeedRadPerSec = Math.max(-rotationLimit, Math.min(rotationLimit, rotationSpeedRadPerSec));

		Logging.logDouble("/DriveCommand/RotationSpeed",
				Units.radiansToRotations(rotationSpeedRadPerSec), "rps", Logging.Destination.LOG_ONLY);

		ChassisVelocities speeds = new ChassisVelocities(limitedVx, limitedVy, rotationSpeedRadPerSec)
				.toRobotRelative(chassis.getEstimatedPose().getRotation());

		chassis.setTargetSpeeds(speeds);
	}

	/**
	 * Moves the requested velocity toward the target. The part of the change that
	 * slows the robot down is limited by the decel limit; speeding up and turning
	 * the direction of travel share the accel limit.
	 */
	private void limitTranslation(double targetVx, double targetVy) {
		double now = MathSharedStore.getTimestamp();
		double dt = now - lastTimestamp;
		lastTimestamp = now;
		double accelBudget = kTranslationAccelLimit * dt;
		double decelBudget = kTranslationDecelLimit * dt;

		// The limiter only remembers what it asked for, never what the robot did, and
		// that is deliberate. Snapping it to the measured speed was tried: pinned
		// against
		// an obstacle the wheels read zero, so every push got cut back to a crawl a few
		// times a second and the robot felt stuck. Reversing is handled below instead
		double changeX = targetVx - limitedVx;
		double changeY = targetVy - limitedVy;
		double speed = Math.hypot(limitedVx, limitedVy);

		if (speed < 1e-6) {
			// Standing still: everything is speeding up
			double change = Math.hypot(changeX, changeY);
			if (change > accelBudget) {
				changeX *= accelBudget / change;
				changeY *= accelBudget / change;
			}
		} else {
			// Split the change along the current velocity (negative slows down, positive
			// speeds up) and across it (turns the direction of travel)
			double unitX = limitedVx / speed;
			double unitY = limitedVy / speed;
			double along = changeX * unitX + changeY * unitY;
			double acrossX = changeX - along * unitX;
			double acrossY = changeY - along * unitY;

			// Braking stops at zero: a reversal brakes first, then speeds up the other way
			// at the accel limit on the next loops. Pulling the stick against the motion
			// brakes at once instead of riding the ramp down: against an obstacle the robot
			// is already stopped, and with the wheels slipping the measured speed cannot
			// say so, which left the ramp as half a second of nothing before backing off.
			// On open carpet it asks the tires for a little more than they have for a
			// moment, which is what a hard pull back means
			boolean reversing = targetVx * unitX + targetVy * unitY < 0.0;
			double brakeBudget = reversing ? speed : Math.min(decelBudget, speed);
			double slowing = Math.max(-brakeBudget, Math.min(0.0, along));

			double speedingUp = Math.max(0.0, along);
			double growth = Math.hypot(speedingUp, Math.hypot(acrossX, acrossY));
			double growthScale = growth > accelBudget ? accelBudget / growth : 1.0;

			double alongResult = slowing + speedingUp * growthScale;
			changeX = alongResult * unitX + acrossX * growthScale;
			changeY = alongResult * unitY + acrossY * growthScale;
		}
		limitedVx += changeX;
		limitedVy += changeY;

		if (Math.hypot(limitedVx, limitedVy) < 1e-3) {
			limitedVx = 0.0;
			limitedVy = 0.0;
		}
	}

	@Override
	public void end(boolean interrupted) {
		// Per-loop intents and speed modifiers expire automatically.
	}

	@Override
	public boolean isFinished() {
		return false;
	}
}
