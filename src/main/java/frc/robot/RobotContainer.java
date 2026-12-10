// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.overture.lib.energy.EnergyBudget;
import com.overture.lib.gamepads.OverXboxController;
import com.overture.lib.subsystems.vision.CameraConfig;
import com.overture.lib.subsystems.vision.LimelightModel;
import com.overture.lib.subsystems.vision.OverVision;

import java.util.List;
import java.util.function.Supplier;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.util.Units;
import org.wpilib.driverstation.MatchState;

import com.overture.lib.utils.Logging;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.RobotModeTriggers;

import java.util.function.BooleanSupplier;
import frc.robot.Subsystems.Chassis.BLinePaths;
import frc.robot.Subsystems.Chassis.Chassis;
import frc.robot.Subsystems.Hood.Hood;
import frc.robot.Subsystems.Hood.HoodConstants;
import frc.robot.Subsystems.Indexer.Indexer;
import frc.robot.commands.LaunchConstants;
import frc.robot.Subsystems.Intake.Pivot.Pivot;
import frc.robot.Subsystems.Intake.Pivot.PivotConstants;
import frc.robot.Subsystems.Intake.Rollers.Roller;
import frc.robot.Subsystems.Shooter.Shooter;
import frc.robot.Subsystems.Shooter.ShooterConstants;
import frc.robot.Subsystems.Superstructure.Superstructure;
import frc.robot.commands.DriveCommand;
import frc.robot.commands.LaunchCommand;
import frc.robot.commands.LaunchModes;
import frc.robot.commands.autos.AutoCommands;
import frc.robot.commands.autos.AutoRoutines;

public class RobotContainer {

	// Subsystems
	private final PowerDistribution pdh = new PowerDistribution(CANPort.CAN_S0, 1, ModuleType.REV);
	protected Hood hood = new Hood();
	protected Pivot pivot = new Pivot();
	protected Roller roller = new Roller();
	protected Indexer indexer = new Indexer();
	protected Shooter shooter = new Shooter();
	private final Superstructure superstructure = new Superstructure(pivot, roller);
	public final Chassis chassis = new Chassis(pdh, pivot::getPosition);

	// Controllers. There is no operator controller, the driver does everything
	private final OverXboxController driver = new OverXboxController(0, 0.20, 0.2);

	// Vision: unified OverVision subsystem feeding SlipAwarePoseEstimator
	private final Field tagLayout = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);

	private static final String limelightRightName = "limelight-right";
	private static final String limelightLeftName = "limelight-left";

	private static final int bluePipeline = 0;
	private static final int redPipeline = 1;

	private final OverVision vision = createVision();

	// Autonomous
	private final BLinePaths paths = new BLinePaths(chassis);
	private final Selectable<Command> autoChooser = new Selectable<>();
	private final java.util.Map<String, Command> autoByName = new java.util.LinkedHashMap<>();
	private final java.util.Map<Command, Supplier<Pose2d>> autoStartPoses = new java.util.IdentityHashMap<>();

	// Shooter trims via WPILib 2027 Tunables, 1.0 means the table as it is
	private final TunableDouble hubShooterMulti = Tunables.addDouble("/LaunchCommand/HubShooterMulti", 1.0);
	private final TunableDouble passShooterMulti = Tunables.addDouble("/LaunchCommand/PassShooterMulti", 1.0);

	// Whether the driver is holding one of the intake buttons
	private final BooleanSupplier intakeInUse = driver.leftTrigger().or(driver.x());

	// The building blocks the autos share
	private final AutoCommands autos = new AutoCommands(shooter, hood, chassis, indexer, pivot, roller,
			() -> getShooterMulti(LaunchModes.HUB));

	public RobotContainer() {
		registerEnergyConsumers();
		configDriverBindings();
		configureAutos();
	}

	/** Registers all mechanisms in priority order with the chassis's whole-robot {@link EnergyBudget}. */
	private void registerEnergyConsumers() {
		EnergyBudget budget = chassis.getEnergyBudget();
		shooter.registerWithEnergyBudget(budget, EnergyBudget.kPriorityCritical);
		hood.registerWithEnergyBudget(budget, EnergyBudget.kPriorityCritical);
		pivot.registerWithEnergyBudget(budget, EnergyBudget.kPriorityAuxiliary);
		indexer.registerWithEnergyBudget(budget, EnergyBudget.kPriorityAuxiliary);
		roller.registerWithEnergyBudget(budget, EnergyBudget.kPriorityDrivetrain + 5);
	}

	public void configDriverBindings() {
		chassis.setDefaultCommand(new DriveCommand(chassis, driver));

		shooter.setDefaultCommand(shooter.trackVelocity(() -> {
			double dist = chassis.getEstimatedPose().getTranslation().getDistance(LaunchConstants.getHubPose());
			return org.wpilib.units.Units.RotationsPerSecond.of(
					LaunchConstants.DistanceToShooterForHub.get(dist) * getShooterMulti(LaunchModes.HUB));
		}));

		hood.setDefaultCommand(
				Commands.either(
						hood.run(() -> {
							Pose2d pose = chassis.getEstimatedPose();
							if (AutoCommands.isInTrench(pose)) {
								hood.setMotor(HoodConstants.States.Close);
							} else {
								double dist = pose.getTranslation().getDistance(LaunchConstants.getHubPose());
								hood.setMotor(org.wpilib.units.Units.Degrees.of(
										LaunchConstants.DistanceToHoodForHub.get(dist)));
							}
						}),
						hood.HoodHoming(),
						hood::isHomed));

		// Between shots the indexer keeps the fuel ready at the shooter

		indexer.setDefaultCommand(indexer.preloadShooter());

		driver.view().onTrue(chassis.resetHeadingCommand());

		RobotModeTriggers.teleop().whileTrue(chassis.corridorAssist(Chassis.trenchCorridors()));

		RobotModeTriggers.teleop().whileTrue(
				superstructure.teleopIntakeCommand(driver.leftTrigger(), driver.x()));

		driver.menu().onTrue(hood.HoodHoming());

		driver.rightTrigger().whileTrue(new LaunchCommand(shooter, hood, chassis, indexer, pivot, roller,
				superstructure, LaunchModes.HUB, () -> getShooterMulti(LaunchModes.HUB), intakeInUse));
		driver.leftBumper().whileTrue(new LaunchCommand(shooter, hood, chassis, indexer, pivot, roller,
				superstructure, LaunchModes.PASS, () -> getShooterMulti(LaunchModes.PASS), intakeInUse));
		driver.rightBumper().onTrue(chassis.dodge(driver.rightBumper(), driver));
	}

	private void addAuto(String name, Command cmd, Supplier<Pose2d> startPose) {
		autoChooser.add(name, cmd);
		autoByName.put(name, cmd);
		if (startPose != null) {
			autoStartPoses.put(cmd, startPose);
		}
	}

	/** Configures autonomous routines and registers the disabled starting-line pose alert. */
	private void configureAutos() {
		Command none = Commands.none();
		autoChooser.addDefault("None", none);
		autoByName.put("None", none);

		addAuto("Double pass right", AutoRoutines.DoublePass(paths, autos, false),
				() -> paths.getStartPose("firstpass", false));
		addAuto("Double pass left", AutoRoutines.DoublePass(paths, autos, true),
				() -> paths.getStartPose("firstpass", true));
		addAuto("Alternate double pass right", AutoRoutines.AlternateDoublePass(paths, autos, false),
				() -> paths.getStartPose("firstpass", false));
		addAuto("Alternate double pass left", AutoRoutines.AlternateDoublePass(paths, autos, true),
				() -> paths.getStartPose("firstpass", true));
		addAuto("Follower Extended right", AutoRoutines.FollowerExtended(paths, autos, false),
				() -> paths.getStartPose("FollowerExtended", false));
		addAuto("Follower Extended left", AutoRoutines.FollowerExtended(paths, autos, true),
				() -> paths.getStartPose("FollowerExtended", true));
		addAuto("Follower Close right", AutoRoutines.FollowerClose(paths, autos, false),
				() -> paths.getStartPose("FollowerClose", false));
		addAuto("Follower Close left", AutoRoutines.FollowerClose(paths, autos, true),
				() -> paths.getStartPose("FollowerClose", true));
		addAuto("Follower CloseTrench right", AutoRoutines.FollowerCloseTrench(paths, autos, false),
				() -> paths.getStartPose("FollowerCloseTrench", false));
		addAuto("Follower CloseTrench left", AutoRoutines.FollowerCloseTrench(paths, autos, true),
				() -> paths.getStartPose("FollowerCloseTrench", true));

		Tunables.publish("/AutoChooser", autoChooser);
		chassis.startPoseAlert(this::getSelectedAutoStartPose, 0.25, Rotation2d.fromDegrees(10.0));
	}

	/** Returns the expected starting pose of the currently selected auto, or {@code null} for None. */
	private Pose2d getSelectedAutoStartPose() {
		Command selected = getAutonomousCommand();
		Supplier<Pose2d> supplier = selected != null ? autoStartPoses.get(selected) : null;
		return supplier != null ? supplier.get() : null;
	}

	public Command getAutonomousCommand() {
		String envAuto = System.getenv("SHELBY_AUTO");
		if (envAuto != null && autoByName.containsKey(envAuto)) {
			return autoByName.get(envAuto);
		}
		return autoChooser.getSelected();
	}

	// The robot plays with the intake out, Robot.teleopInit schedules this once
	public Command intakeOut() {
		return pivot.setPosition(PivotConstants.States.Open);
	}

	public void updateTelemetry() {
		hood.updateTelemetry();
		pivot.updateTelemetry();
		indexer.updateTelemetry();
		shooter.updateTelemetry();

		driver.updateTelemetry();

		Logging.logDouble("/Match/Time", MatchState.getMatchTime(), "s", Logging.Destination.DASHBOARD_ONLY);
		Logging.logBoolean("/Vision/AnyTagVisible", isAnyTagVisible(), Logging.Destination.DASHBOARD_ONLY);
	}

	/**
	 * Reads the live dashboard shooter velocity trim multiplier for {@code launchMode}.
	 *
	 * @param launchMode active hub or pass shot mode
	 * @return velocity trim multiplier
	 */
	private double getShooterMulti(LaunchModes launchMode) {
		if (launchMode == LaunchModes.PASS) {
			return passShooterMulti.get();
		}
		return hubShooterMulti.get();
	}

	/**
	 * Returns whether any configured AprilTag camera currently sees a fresh target.
	 *
	 * @return {@code true} if at least one camera sees an AprilTag
	 */
	public boolean isAnyTagVisible() {
		return vision.hasAnyTarget();
	}

	/** Builds the unified {@link OverVision} subsystem with typed Limelight configs and alliance pipelines. */
	private OverVision createVision() {
		OverVision.Defaults defaults = new OverVision.Defaults();
		defaults.yawCorrectionThresholdDegrees = 10.0;
		List<CameraConfig> cameras = List.of(
				CameraConfig.limelight(limelightLeftName,
						new Transform3d(
								Units.inchesToMeters(-13.659907), Units.inchesToMeters(1.7318223), Units.inchesToMeters(14.785706),
								new Rotation3d(0.0, Units.degreesToRadians(-15.0), Math.PI)))
						.withModel(LimelightModel.LL4)
						.withAlliancePipelines(bluePipeline, redPipeline),
				CameraConfig.limelight(limelightRightName,
						new Transform3d(
								Units.inchesToMeters(-13.463993), Units.inchesToMeters(-1.732177), Units.inchesToMeters(14.999332),
								new Rotation3d(0.0, Units.degreesToRadians(-30.0), Math.PI)))
						.withModel(LimelightModel.LL4)
						.withAlliancePipelines(bluePipeline, redPipeline));
		return new OverVision(tagLayout, chassis, defaults, cameras);
	}
}
