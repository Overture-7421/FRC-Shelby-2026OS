package frc.robot.Subsystems.Intake.Rollers;

import static edu.wpi.first.units.Units.Volts;

import com.overture.lib.subsystems.NeutralMode;
import com.overture.lib.subsystems.mechanisms.RollerMechanism;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;

/**
 * Shelby's 2-motor intake rollers built on OvertureLib's {@link RollerMechanism} with automatic
 * {@code EnergyBudget} current reporting and health alerts.
 */
public class Roller extends RollerMechanism {
	private Voltage target = Volts.of(0.0);

	public Roller() {
		super(
				Config.builder("Rollers", RollerConstants.motorCanId, Constants.RobotConstants.rio)
						.addFollower(RollerConstants.MotorCanId2, true)
						.gearRatio(RollerConstants.GearRatio)
						.inverted(true)
						.neutralMode(NeutralMode.COAST)
						.currentLimitsAmps(100.0, 40.0)
						.minSupplyCurrentPerMotorAmps(10.0)
						.build());
	}

	// Drives the motor straight away, for commands that move the rollers every loop
	public void setTarget(Voltage targetSetter) {
		target = targetSetter;
		setVoltage(targetSetter.in(Volts));
	}

	public double getTarget() {
		return target.baseUnitMagnitude();
	}

	public Command setVoltage(Voltage volts) {
		return runOnce(() -> setTarget(volts));
	}

	public double getVoltage() {
		return getAppliedVoltage();
	}

	public double getVelocity() {
		return getVelocityRps();
	}
}
