// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.autos;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.overture.lib.utils.AllianceFlip;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.geometry.Pose2d;
import frc.robot.Subsystems.Chassis.Chassis;
import frc.robot.Subsystems.Hood.Hood;
import frc.robot.Subsystems.Hood.HoodConstants;
import frc.robot.Subsystems.Indexer.Indexer;
import frc.robot.Subsystems.Intake.Pivot.Pivot;
import frc.robot.Subsystems.Intake.Pivot.PivotConstants;
import frc.robot.Subsystems.Intake.Rollers.Roller;
import frc.robot.Subsystems.Intake.Rollers.RollerConstants;
import frc.robot.Subsystems.Shooter.Shooter;
import frc.robot.commands.LaunchCommand;
import frc.robot.commands.LaunchConstants;
import frc.robot.commands.LaunchModes;
import bline.commands.FollowPathV2;

import java.util.function.DoubleSupplier;

/**
 * The pieces every auto is built from. Each auto class strings these together
 * with its paths, so the robot behaves the same way in every auto and a change
 * here reaches all of them.
 */
public final class AutoCommands {
	private static final double kEmptyHopperDelaySeconds = 0.35;

	private final Shooter shooter;
	private final Hood hood;
	private final Chassis chassis;
	private final Indexer indexer;
	private final Pivot pivot;
	private final Roller roller;
	private final DoubleSupplier hubMulti;

	/**
	 * Builds shared autonomous command factories and registers BLine event triggers.
	 *
	 * @param shooter flywheel subsystem
	 * @param hood adjustable hood subsystem
	 * @param chassis swerve chassis
	 * @param indexer fuel indexer subsystem
	 * @param pivot intake pivot subsystem
	 * @param roller intake roller subsystem
	 * @param hubMulti hub shooter trim from the dashboard, read fresh each loop
	 */
	public AutoCommands(Shooter shooter, Hood hood, Chassis chassis, Indexer indexer, Pivot pivot, Roller roller,
			DoubleSupplier hubMulti) {
		this.shooter = shooter;
		this.hood = hood;
		this.chassis = chassis;
		this.indexer = indexer;
		this.pivot = pivot;
		this.roller = roller;
		this.hubMulti = hubMulti;

		FollowPathV2.registerEventTrigger("intakeOn", () -> roller.setTarget(RollerConstants.IntakingVoltage));
		FollowPathV2.registerEventTrigger("intakeOff", () -> roller.setTarget(RollerConstants.OffVoltage));
		FollowPathV2.registerEventTrigger("preSpinHub", this::preSpinShooterForHub);
	}

	/** Spins up the flywheel toward the live hub-distance target during approach legs. */
	private void preSpinShooterForHub() {
		double dist = chassis.getEstimatedPose().getTranslation().getDistance(LaunchConstants.getHubPose());
		double targetRps = LaunchConstants.DistanceToShooterForHub.get(dist) * hubMulti.getAsDouble();
		shooter.setMotor(RotationsPerSecond.of(targetRps));
	}

	/**
	 * Aims at the hub and feeds whenever the shot is ready, ending early once detected fuel has
	 * emptied for {@value #kEmptyHopperDelaySeconds} s, or falling back safely to {@code seconds}.
	 *
	 * @param seconds maximum time to keep shooting
	 * @return hub-shot autonomous step
	 */
	public Command hubShot(double seconds) {
		boolean[] sawFuel = {false};
		double[] emptySinceSec = {Double.NaN};
		return new LaunchCommand(shooter, hood, chassis, indexer, pivot, roller,
				LaunchModes.HUB, hubMulti, () -> false)
				.beforeStarting(() -> {
					sawFuel[0] = false;
					emptySinceSec[0] = Double.NaN;
				})
				.until(() -> {
					boolean hasFuel = indexer.isHopperFull() || indexer.isShooterFull();
					if (hasFuel) {
						sawFuel[0] = true;
						emptySinceSec[0] = Double.NaN;
						return false;
					}
					if (!sawFuel[0]) {
						return false;
					}
					double now = org.wpilib.system.Timer.getTimestamp();
					if (!Double.isFinite(emptySinceSec[0])) {
						emptySinceSec[0] = now;
						return false;
					}
					return (now - emptySinceSec[0]) >= kEmptyHopperDelaySeconds;
				})
				.withTimeout(seconds);
	}

	/** Returns true when the robot is inside or near any overhead trench arm (blue or red). */
	public static boolean isInTrench(Pose2d pose) {
		double x = pose.getX();
		double y = pose.getY();
		boolean inTrenchBandY = y < 1.50 || y > (AllianceFlip.getFieldWidth() - 1.50);
		boolean inBlueTrenchX = x >= 3.50 && x <= 5.75;
		boolean inRedTrenchX = x >= (AllianceFlip.getFieldLength() - 5.75)
				&& x <= (AllianceFlip.getFieldLength() - 3.50);
		return inTrenchBandY && (inBlueTrenchX || inRedTrenchX);
	}

	/**
	 * Drives a path with the intake out and the rollers in, keeping the flywheel at live hub speed
	 * and pre-positioning the hood to the live hub angle whenever clear of the trench.
	 */
	public Command intakeAlong(Command path) {
		Command hoodPrep = homeHood().andThen(hood.run(() -> {
			Pose2d pose = chassis.getEstimatedPose();
			if (isInTrench(pose)) {
				hood.setMotor(HoodConstants.States.Close);
			} else {
				double dist = pose.getTranslation().getDistance(LaunchConstants.getHubPose());
				hood.setMotor(Degrees.of(LaunchConstants.DistanceToHoodForHub.get(dist)));
			}
		}));
		Command flywheelPrep = shooter.trackVelocity(() -> {
			double dist = chassis.getEstimatedPose().getTranslation().getDistance(LaunchConstants.getHubPose());
			return RotationsPerSecond.of(
					LaunchConstants.DistanceToShooterForHub.get(dist) * hubMulti.getAsDouble());
		});
		return Commands.deadline(
				path,
				Commands.parallel(
						pivot.setPosition(PivotConstants.States.Open),
						roller.setVoltage(RollerConstants.IntakingVoltage)),
				hoodPrep,
				flywheelPrep)
				.andThen(roller.setVoltage(RollerConstants.OffVoltage));
	}

	private Command homeHood() {
		return Commands.either(Commands.none(), hood.HoodHoming(), hood::isHomed);
	}
}
