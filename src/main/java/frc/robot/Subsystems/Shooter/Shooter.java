package frc.robot.Subsystems.Shooter;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.overture.lib.subsystems.NeutralMode;
import com.overture.lib.subsystems.mechanisms.FlywheelMechanism;
import com.overture.lib.utils.Logging;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import java.util.function.Supplier;

/**
 * Shelby's 4-motor hooded shooter flywheel built on OvertureLib's {@link FlywheelMechanism} with
 * acceleration-ramped Motion Magic velocity control, coast-only reverse protection, live trim
 * offsets, and automatic {@code EnergyBudget} current reporting.
 */
public class Shooter extends FlywheelMechanism {
	public Shooter() {
		super(
				Config.builder("Shooter", ShooterConstants.leaderCanId, Constants.RobotConstants.rio)
						// One linkage for all four. The right motors are mounted mirrored, they follow
						// opposed or they fight the shaft (bottom right read negative on the robot).
						.addFollower(ShooterConstants.MotorCanId2, false)
						.addFollower(ShooterConstants.MotorCanId3, true)
						.addFollower(ShooterConstants.MotorCanId4, true)
						.gearRatio(ShooterConstants.Control.SensorToMechanismRatio)
						.inverted(true)
						.neutralMode(NeutralMode.COAST)
						.useMotionMagicVelocity(true)
						.motionMagic(
								0.0,
								ShooterConstants.Control.AccelerationLimit.in(RotationsPerSecondPerSecond))
						.pid(ShooterConstants.Control.kP, 0.0, 0.0)
						.feedforward(0.0, ShooterConstants.Control.kV)
						.idleVelocityRps(ShooterConstants.IdleSpeed.in(RotationsPerSecond))
						.toleranceRps(ShooterConstants.Control.AcceptedError.in(RotationsPerSecond))
						.currentLimitsAmps(80.0, 35.0)
						.minSupplyCurrentPerMotorAmps(15.0)
						// The flywheel never brakes backwards.
						.customizeTalonConfig(cfg -> cfg.Voltage.withPeakReverseVoltage(0.0))
						.build());
	}

	public Command setVoltage(Voltage volts) {
		return runOnce(() -> setVoltage(volts.in(Volts)));
	}

	public Command setVelocity(AngularVelocity rps) {
		return run(() -> setMotor(rps)).until(this::isAtTarget);
	}

	public Command trackVelocity(Supplier<AngularVelocity> rps) {
		return run(() -> setMotor(rps.get()));
	}

	public void setMotor(AngularVelocity rps) {
		setTargetVelocityRps(rps.in(RotationsPerSecond));
	}

	public double getTarget() {
		return getTargetRps();
	}

	public double getVelocity() {
		return getVelocityRps();
	}

	public boolean isNearTarget() {
		return Math.abs(getTarget() - getVelocity())
				< ShooterConstants.Control.FeedingError.in(RotationsPerSecond);
	}

	public Command AddOffset(int addedOffset) {
		return runOnce(() -> addOffsetRps(addedOffset));
	}

	public void updateTelemetry() {
		Logging.logDouble("/Subsystems/Shooter/Velocity", getVelocity(), "rps", Logging.Destination.LOG_ONLY);
		Logging.logDouble("/Subsystems/Shooter/Target", getTarget(), "rps", Logging.Destination.LOG_ONLY);
	}
}
