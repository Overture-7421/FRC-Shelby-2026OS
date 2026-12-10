package frc.robot.Subsystems.Intake.Pivot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;

import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.overture.lib.sensors.CanCoderConfig;
import com.overture.lib.subsystems.CoastRequest;
import com.overture.lib.subsystems.NeutralMode;
import com.overture.lib.subsystems.mechanisms.AbsoluteEncoderConfig;
import com.overture.lib.subsystems.mechanisms.ArmMechanism;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;

/**
 * Shelby's fused-CANcoder intake pivot built on OvertureLib's {@link ArmMechanism}, using
 * non-blocking Dynamic Motion Magic ({@link #setTargetDegreesSlow}) for slow hopper compression
 * instead of runtime blocking CAN config writes.
 */
public class Pivot extends ArmMechanism {
	public Pivot() {
		super(
				Config.builder("Pivot", PivotConstants.motorCanId, Constants.RobotConstants.rio)
						.gearRatio(PivotConstants.RotorToSensorRatio)
						.inverted(true)
						.neutralMode(NeutralMode.BRAKE)
						.coastRequest(CoastRequest.AUTOMATIC)
						.gravityCompensation(false)
						.rangeDegrees(0.0, 125.0)
						.toleranceDegrees(PivotConstants.Control.AcceptedError.in(Degrees))
						.pid(PivotConstants.Control.kP, 0.0, 0.0)
						.feedforward(0.0, PivotConstants.Control.kV)
						.motionMagic(
								PivotConstants.Control.CruiseVelocity.in(RotationsPerSecond),
								PivotConstants.Control.AccelerationLimit.in(RotationsPerSecondPerSecond))
						.currentLimitsAmps(75.0, 30.0)
						.minSupplyCurrentPerMotorAmps(15.0)
						.absoluteEncoder(
								AbsoluteEncoderConfig.fused(
										buildCanCoderConfig(), PivotConstants.RotorToSensorRatio, 1.0))
						.build());
	}

	private static CanCoderConfig buildCanCoderConfig() {
		CanCoderConfig cfg = new CanCoderConfig();
		cfg.CanCoderId = PivotConstants.CCCanId;
		cfg.SensorDirection = SensorDirectionValue.Clockwise_Positive;
		cfg.Offset = PivotConstants.Control.EncoderOffSet.in(Rotations);
		return cfg;
	}

	public Command setPosition(Angle position) {
		return run(() -> setMotor(position)).until(this::isAtTarget);
	}

	public Command setPositionSlow(Angle position) {
		return run(() -> setMotorSlow(position)).until(this::isAtTarget);
	}

	public void setMotor(Angle position) {
		setTargetDegrees(position.in(Degrees));
	}

	public void setMotorSlow(Angle position) {
		setTargetDegreesSlow(
				position.in(Degrees),
				PivotConstants.Control.CompressSpeedScale,
				PivotConstants.Control.CompressAccelScale);
	}

	public double getTarget() {
		return getTargetDegrees();
	}

	public double getPosition() {
		return getAngleDegrees();
	}

	public double getError() {
		return Math.abs(getTarget() - getPosition());
	}

	public void updateTelemetry() {
		SmartDashboard.putBoolean("Subsystems/Pivot/AtTarget", isAtTarget());
	}
}
