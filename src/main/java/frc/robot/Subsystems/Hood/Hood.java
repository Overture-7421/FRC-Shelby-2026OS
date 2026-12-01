package frc.robot.Subsystems.Hood;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.overture.lib.motorcontrollers.OverTalonFX;

import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.filter.Debouncer.DebounceType;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Voltage;
import com.overture.lib.utils.Logging;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants;

public class Hood extends SubsystemBase {
	protected OverTalonFX hoodMotor;
	private Angle target = Degrees.of(0.0);

	private double positionDegrees = 0.0;
	private double velocityDegreesPerSecond = 0.0;

	private MotionMagicVoltage motionMagicRequest = new MotionMagicVoltage(0.0)
			.withEnableFOC(true);
	private VoltageOut voltageRequest = new VoltageOut(0.0);

	private boolean homed = false;
	private final Debouncer touchingDebouncer = new Debouncer(HoodConstants.Control.HomingSettleTime,
			DebounceType.RISING);


	private int multiplier = 0;
	private final double manualOffset = 1.0;
	
	public Hood() {
		hoodMotor = new OverTalonFX(HoodConstants.motorConfig(), HoodConstants.motorCanId,
				Constants.RobotConstants.rio);

	}

	public Command setPosition(Angle position) {
		return run(() -> {
			setMotor(position);
		}).until(() -> isAtTarget());
	}

	// A setPosition that never ends, for the default command
	public Command holdPosition(Angle position) {
		return run(() -> {
			setMotor(position);
		});
	}

	public void setMotor(Angle position) {
		Angle estimatedAngle = position.plus(Degrees.of(manualOffset * multiplier));
		if (estimatedAngle.gt(HoodConstants.States.Max)) {
			target = HoodConstants.States.Max;
		} else if (estimatedAngle.lt(HoodConstants.States.Min)) {
			target = HoodConstants.States.Min;
		} else {
			target = estimatedAngle;
		}

		if (homed) {
			hoodMotor.setControl(motionMagicRequest.withPosition(target));
		}
	}

	private void setVoltage(Voltage volts) {
		hoodMotor.setControl(voltageRequest.withOutput(volts));
	}

	public Command setVoltageCommand(Voltage volts){
		return runOnce(() -> setVoltage(volts));
	}

	public double getTarget() {
		return target.in(Degrees);
	}

	public double getPosition() {
		return positionDegrees;
	}

	public double getVelocity() {
		return velocityDegreesPerSecond;
	}

	public double getError() {
		return Math.abs(getTarget() - getPosition());
	}

	public boolean isHomed() {
		return homed;
	}

	public boolean isAtTarget() {
		return homed && (getError() < HoodConstants.Control.AcceptedError.in(Degrees));
	}

	private boolean isHome() {
		return touchingDebouncer.calculate(
				Math.abs(getVelocity()) < HoodConstants.Control.HomingSpeedThreshold.in(DegreesPerSecond));
	}

	public Command HoodHoming() {
		return runOnce(() -> {
			homed = false;
			touchingDebouncer.calculate(false);
		}).andThen(run(() -> {
			setVoltage(Volts.of(HoodConstants.Control.HomingVoltage.in(Volts)));
		}).until(() -> isHome())).finallyDo((interrupted) -> {
			setVoltage(Volts.of(0.0));
			if (!interrupted) {
				hoodMotor.setPosition(HoodConstants.Control.HomedPosition);
				homed = true;
			}
		});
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
		Logging.logBoolean("/Subsystems/Hood/AtTarget", isAtTarget(), Logging.Destination.LOG_ONLY);
		Logging.logDouble("/Subsystems/Hood/Velocity", getVelocity(), "deg/s", Logging.Destination.LOG_ONLY);
		Logging.logBoolean("/Subsystems/Hood/Homed", homed, Logging.Destination.LOG_ONLY);
	}

	@Override
	public void periodic() {
		positionDegrees = Units.rotationsToDegrees(hoodMotor.getPosition().getValueAsDouble());
		velocityDegreesPerSecond = Units.rotationsToDegrees(hoodMotor.getVelocity().getValueAsDouble());
	}

}
