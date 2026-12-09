// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Chassis;

import bline.commands.FollowPathV2;
import bline.following.DriveType;
import bline.path.Path;
import com.overture.lib.utils.AllianceFlip;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;

import java.util.HashMap;
import java.util.Map;
import java.util.Set;

/**
 * Hands the chassis to BLine and builds the commands that follow its paths.
 */
public final class BLinePaths {
	private final Chassis chassis;

	private static final double MinVelocityMetersPerSec = 0.3;
	private static final double MinVelocityDegPerSec = 20.0;
	private final FollowPathV2.Builder builder;

	private final Map<String, Path> loadedPaths = new HashMap<>();
	private boolean warmedUp = false;

	public BLinePaths(Chassis chassis) {
		this.chassis = chassis;

		builder = new FollowPathV2.Builder(
				DriveType.SWERVE,
				chassis,
				chassis::getEstimatedPose,
				chassis::resetPose,
				chassis::getCurrentSpeeds,
				chassis::setTargetSpeeds,
				new PIDController(3.5, 0.0, 0.15),
				new PIDController(6.0, 0.0, 0.3),
				new PIDController(4.0, 0.0, 0.0))
				.withDefaultShouldFlip();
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
			FollowPathV2 cmd = builder.build(path).withShouldMirror(() -> mirrored);
			return resetPose ? cmd.withPoseReset() : cmd;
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
				new PIDController(3.5, 0.0, 0.15),
				new PIDController(6.0, 0.0, 0.3),
				new PIDController(4.0, 0.0, 0.0))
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
