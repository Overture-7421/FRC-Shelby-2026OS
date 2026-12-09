package frc.robot.Subsystems.Shooter;

import static edu.wpi.first.units.Units.RevolutionsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import java.util.function.Supplier;

import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.overture.lib.motorcontrollers.OverTalonFX;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import com.overture.lib.utils.Logging;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import com.overture.lib.energy.MechanismCurrentLimiter;

public class Shooter extends SubsystemBase {
	protected OverTalonFX shooterMotorLead;
	protected OverTalonFX shooterMotor2;
	protected OverTalonFX shooterMotor3;
	protected OverTalonFX shooterMotor4;
	private final MechanismCurrentLimiter currentLimiter;

	private AngularVelocity target = RotationsPerSecond.of(0.0);

	private double velocityRps = 0.0;

	private VoltageOut voltageRequest = new VoltageOut(0.0);
	private MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0.0)
			.withEnableFOC(true);


	private int multiplier = 0;
	private final double manualOffset = 1.0;

	public Shooter() {
		shooterMotorLead = new OverTalonFX(ShooterConstants.motorConfig(), ShooterConstants.leaderCanId,
				Constants.RobotConstants.rio);
		shooterMotor2 = new OverTalonFX(ShooterConstants.motorConfig(), ShooterConstants.MotorCanId2, Constants.RobotConstants.rio);
		shooterMotor3 = new OverTalonFX(ShooterConstants.motorConfig(), ShooterConstants.MotorCanId3, Constants.RobotConstants.rio);
		shooterMotor4 = new OverTalonFX(ShooterConstants.motorConfig(), ShooterConstants.MotorCanId4, Constants.RobotConstants.rio);


		// One linkage for all four. The right motors are mounted mirrored, they follow
		// opposed or they fight the shaft (bottom right read negative on the robot)
		shooterMotor2.setFollow(ShooterConstants.leaderCanId, false);
		shooterMotor3.setFollow(ShooterConstants.leaderCanId, true);
		shooterMotor4.setFollow(ShooterConstants.leaderCanId, true);
		currentLimiter = new MechanismCurrentLimiter(
				ShooterConstants.motorConfig().CurrentLimits, 15.0, 35.0,
				shooterMotorLead, shooterMotor2, shooterMotor3, shooterMotor4);
	}

	/**
	 * Asynchronously updates the 4-motor shooter supply-current cap for {@code EnergyBudget}.
	 *
	 * @param totalSubsystemAmps total supply current allowance for all 4 shooter motors, in amps
	 */
	public void setSupplyCurrentLimitAmps(double totalSubsystemAmps) {
		currentLimiter.applyTotalLimitAmps(totalSubsystemAmps);
	}

	public Command setVoltage(Voltage volts) {
		return runOnce(() -> shooterMotorLead.setControl(voltageRequest.withOutput(volts)));
	}

	public Command setVelocity(AngularVelocity rps) {
		return run(() -> {
			setMotor(rps);
		}).until(() -> isAtTarget());
	}

	public Command trackVelocity(Supplier<AngularVelocity> rps) {
		return run(() -> {
			setMotor(rps.get());
		});
	}

	public void setMotor(AngularVelocity rps) {
		target = rps.plus(RevolutionsPerSecond.of(manualOffset * multiplier));

		shooterMotorLead.setControl(velocityRequest.withVelocity(target));
	}

	// Lets the wheel coast down. Called when a launch ends, the shooter has no
	// default command that would do it
	public void stop() {
		target = RotationsPerSecond.of(0.0);
		shooterMotorLead.setControl(voltageRequest.withOutput(ShooterConstants.OffVoltage));
	}

	public double getTarget() {
		return target.in(RotationsPerSecond);
	}

	public double getVelocity() {
		return velocityRps;
	}

	public boolean isAtTarget() {
		return (Math.abs(getTarget() - getVelocity()) < ShooterConstants.Control.AcceptedError.in(RotationsPerSecond));
	}

	public boolean isNearTarget() {
		return (Math.abs(getTarget() - getVelocity()) < ShooterConstants.Control.FeedingError.in(RotationsPerSecond));
	}

	private void addOffset(int addedOffset){
		multiplier = multiplier + addedOffset ;
	}

	public Command AddOffset(int addedOffset){
		return runOnce(() -> {
			addOffset(addedOffset);
		});
	}

	public void updateTelemetry() {
		Logging.logDouble("/Subsystems/Shooter/Velocity", getVelocity(), "rps", Logging.Destination.LOG_ONLY);
		Logging.logDouble("/Subsystems/Shooter/Target", getTarget(), "rps", Logging.Destination.LOG_ONLY);
	}

	@Override
	public void periodic() {
		velocityRps = shooterMotorLead.getVelocity().getValueAsDouble();
	}

}
