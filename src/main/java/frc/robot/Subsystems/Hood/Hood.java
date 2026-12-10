package frc.robot.Subsystems.Hood;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.overture.lib.subsystems.CoastRequest;
import com.overture.lib.subsystems.NeutralMode;
import com.overture.lib.subsystems.mechanisms.ArmMechanism;
import com.overture.lib.subsystems.mechanisms.HomingConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;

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
				MathUtil.clamp(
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
		SmartDashboard.putBoolean("Subsystems/Hood/AtTarget", isAtTarget());
		SmartDashboard.putNumber("Subsystems/Hood/Velocity", getVelocity());
		SmartDashboard.putBoolean("Subsystems/Hood/Homed", isHomed());
	}
}
