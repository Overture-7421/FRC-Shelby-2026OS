package frc.robot.Subsystems.Hood;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;
import static org.wpilib.units.Units.Volts;

import com.overture.lib.subsystems.CoastRequest;
import com.overture.lib.subsystems.NeutralMode;
import com.overture.lib.subsystems.mechanisms.ArmMechanism;
import com.overture.lib.subsystems.mechanisms.HomingConfig;
import com.overture.lib.utils.Logging;
import frc.robot.Constants;
import org.wpilib.command2.Command;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;

/**
 * Shelby's adjustable shooter hood built on OvertureLib's {@link ArmMechanism} with velocity-settled
 * hard-stop homing, pre-homing closed-loop lockout, live trim offsets, and disabled auto-coasting.
 */
public class Hood extends ArmMechanism {
	public Hood() {
		super(
				Config.builder("Hood", HoodConstants.motorCanId, Constants.RobotConstants.rio)
						.gearRatio(HoodConstants.SensorToMechanismRatio)
						.inverted(true)
						.neutralMode(NeutralMode.BRAKE)
						.coastRequest(CoastRequest.AUTOMATIC)
						.gravityCompensation(false)
						.rangeDegrees(0.0, HoodConstants.States.Max.in(Degrees))
						.toleranceDegrees(HoodConstants.Control.AcceptedError.in(Degrees))
						.pid(HoodConstants.Control.kP, 0.0, 0.0)
						.feedforward(0.0, HoodConstants.Control.kV)
						.motionMagic(
								HoodConstants.Control.CruiseVelocity.in(RotationsPerSecond),
								HoodConstants.Control.AccelerationLimit.in(RotationsPerSecondPerSecond))
						.currentLimitsAmps(60.0, 20.0)
						.minSupplyCurrentPerMotorAmps(10.0)
						.homing(
								HomingConfig.velocitySettled(
												HoodConstants.Control.HomingVoltage.in(Volts),
												HoodConstants.Control.HomingSpeedThreshold.in(DegreesPerSecond),
												HoodConstants.Control.HomingSettleTime,
												HoodConstants.Control.HomedPosition.in(Degrees))
										.withRequireHomingBeforeClosedLoop(true))
						.build());
	}

	public Command setPosition(Angle position) {
		return run(() -> setMotor(position)).until(this::isAtTarget);
	}

	// A setPosition that never ends, for the default command
	public Command holdPosition(Angle position) {
		return run(() -> setMotor(position));
	}

	public void setMotor(Angle position) {
		double deg =
				Math.clamp(
						position.in(Degrees),
						HoodConstants.States.Min.in(Degrees),
						HoodConstants.States.Max.in(Degrees));
		setTargetDegrees(deg);
	}

	public Command setVoltageCommand(Voltage volts) {
		return runOnce(() -> setVoltage(volts.in(Volts)));
	}

	public double getTarget() {
		return getTargetDegrees();
	}

	public double getPosition() {
		return getAngleDegrees();
	}

	public double getVelocity() {
		return getVelocityDegreesPerSec();
	}

	public double getError() {
		return Math.abs(getTarget() - getPosition());
	}

	public Command HoodHoming() {
		return homeCommand();
	}

	public Command AddOffset(int addedOffset) {
		return runOnce(() -> addOffsetDegrees(addedOffset));
	}

	public void updateTelemetry() {
		Logging.logBoolean("/Subsystems/Hood/AtTarget", isAtTarget(), Logging.Destination.LOG_ONLY);
		Logging.logDouble("/Subsystems/Hood/Velocity", getVelocity(), "deg/s", Logging.Destination.LOG_ONLY);
		Logging.logBoolean("/Subsystems/Hood/Homed", isHomed(), Logging.Destination.LOG_ONLY);
	}
}
