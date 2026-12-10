// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Chassis;

import bline.commands.FollowPathV2;
import bline.following.DriveType;
import bline.path.Path;
import com.overture.lib.subsystems.swerve.ChassisState;
import com.overture.lib.subsystems.swerve.HighRateChassisController;
import com.overture.lib.utils.AllianceFlip;
import java.util.HashMap;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Hands the chassis to BLine and runs {@link FollowPathV2} at 100 Hz inside {@link
 * Chassis#followHighRate}.
 */
public final class BLinePaths {
	private final Chassis chassis;

	private static final double MinVelocityMetersPerSec = 0.3;
	private static final double MinVelocityDegPerSec = 20.0;
	private static final double kHighRatePeriodSec = 0.01;

	private final Map<String, Path> loadedPaths = new HashMap<>();
	private boolean warmedUp = false;

	public BLinePaths(Chassis chassis) {
		this.chassis = chassis;
	}

	public Command follow(String pathName) {
		return follow(pathName, false);
	}

	public Command follow(String pathName, boolean mirrored) {
		return build(pathName, mirrored, false);
	}

	public Command resetAndFollow(String pathName) {
		return resetAndFollow(pathName, false);
	}

	public Command resetAndFollow(String pathName, boolean mirrored) {
		return build(pathName, mirrored, true);
	}

	/**
	 * Returns the expected field-relative starting pose for {@code pathName}, mirrored and
	 * alliance-flipped to match the active match alliance.
	 *
	 * @param pathName deployed BLine path asset name
	 * @param mirrored {@code true} for the left-side mirrored path variant
	 * @return expected starting pose in field coordinates
	 */
	public Pose2d getStartPose(String pathName, boolean mirrored) {
		Pose2d bluePose = load(pathName).getStartPose();
		Pose2d sidePose = mirrored ? AllianceFlip.mirrorLeftRight(bluePose) : bluePose;
		return AllianceFlip.flipIfRed(sidePose);
	}

	private Command build(String pathName, boolean mirrored, boolean resetPose) {
		Path path = load(pathName);
		if (!warmedUp) {
			warmUp(path);
			warmedUp = true;
		}
		return Commands.defer(() -> {
			AtomicReference<ChassisState> latestState = new AtomicReference<>();
			AtomicReference<ChassisVelocities> latestOutput =
					new AtomicReference<>(new ChassisVelocities());
			AtomicBoolean initialized = new AtomicBoolean(false);
			AtomicBoolean finished = new AtomicBoolean(false);

			FollowPathV2.Builder builder = new FollowPathV2.Builder(
					DriveType.SWERVE,
					chassis,
					() -> {
						ChassisState s = latestState.get();
						return s != null ? s.pose() : chassis.getEstimatedPose();
					},
					chassis::resetPose,
					() -> {
						ChassisState s = latestState.get();
						return s != null ? s.measuredSpeeds() : chassis.getCurrentSpeeds();
					},
					latestOutput::set,
					new PIDController(3.5, 0.0, 0.15, kHighRatePeriodSec),
					new PIDController(6.0, 0.0, 0.3, kHighRatePeriodSec),
					new PIDController(4.0, 0.0, 0.0, kHighRatePeriodSec))
					.withDefaultShouldFlip();

			FollowPathV2 base = builder.build(path).withShouldMirror(() -> mirrored);
			FollowPathV2 cmd = resetPose ? base.withPoseReset() : base;

			return chassis.followHighRate(state -> {
				latestState.set(state);
				if (initialized.compareAndSet(false, true)) {
					cmd.initialize();
				}
				cmd.execute();
				if (cmd.isFinished()) {
					finished.set(true);
					return HighRateChassisController.ControlOutput.of(new ChassisVelocities());
				}
				return HighRateChassisController.ControlOutput.of(latestOutput.get());
			}).until(finished::get).finallyDo(interrupted -> {
				if (initialized.get()) {
					cmd.end(interrupted);
				}
			});
		}, Set.of(chassis));
	}

	private void warmUp(Path path) {
		FollowPathV2 follower = new FollowPathV2.Builder(
				DriveType.SWERVE,
				chassis,
				chassis::getEstimatedPose,
				pose -> {},
				chassis::getCurrentSpeeds,
				speeds -> {},
				new PIDController(3.5, 0.0, 0.15, kHighRatePeriodSec),
				new PIDController(6.0, 0.0, 0.3, kHighRatePeriodSec),
				new PIDController(4.0, 0.0, 0.0, kHighRatePeriodSec))
				.build(path);
		follower.initialize();
		follower.execute();
		follower.end(false);
	}

	private Path load(String pathName) {
		return loadedPaths.computeIfAbsent(pathName, BLinePaths::parse);
	}

	private static Path parse(String pathName) {
		Path path = new Path(pathName);
		Path.PathConstraints constraints = path.getPathConstraints();
		if (constraints.getMinVelocityMetersPerSec().isEmpty()) {
			constraints.setMinVelocityMetersPerSec(MinVelocityMetersPerSec);
		}
		if (constraints.getMinVelocityDegPerSec().isEmpty()) {
			constraints.setMinVelocityDegPerSec(MinVelocityDegPerSec);
		}
		path.setPathConstraints(constraints);
		return path;
	}
}
