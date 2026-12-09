package frc.robot.Subsystems;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.overture.lib.motorcontrollers.OverTalonFX;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Shared asynchronous supply-current limiter for multi-motor mechanism subsystems throttled by
 * {@link com.overture.lib.energy.EnergyBudget}.
 */
public final class MechanismCurrentLimiter {
	private static final ExecutorService kExecutor = Executors.newSingleThreadExecutor(r -> {
		Thread t = new Thread(r, "ShelbyMechanismCurrentLimiter");
		t.setDaemon(true);
		return t;
	});

	private final OverTalonFX[] motors;
	private final CurrentLimitsConfigs baseLimits;
	private final double minPerMotorAmps;
	private final double maxPerMotorAmps;
	private double lastAppliedPerMotorAmps;

	/**
	 * Creates an async current limiter for {@code motors} based on {@code baseLimits}.
	 *
	 * @param baseLimits baseline {@link CurrentLimitsConfigs} from the subsystem's constants
	 * @param minPerMotorAmps minimum allowed supply current limit per motor, in amps
	 * @param maxPerMotorAmps maximum allowed supply current limit per motor, in amps
	 * @param motors motors belonging to this mechanism
	 */
	public MechanismCurrentLimiter(
			CurrentLimitsConfigs baseLimits,
			double minPerMotorAmps,
			double maxPerMotorAmps,
			OverTalonFX... motors) {
		this.motors = motors;
		this.baseLimits = new CurrentLimitsConfigs()
				.withStatorCurrentLimitEnable(baseLimits.StatorCurrentLimitEnable)
				.withStatorCurrentLimit(baseLimits.StatorCurrentLimit)
				.withSupplyCurrentLimitEnable(true)
				.withSupplyCurrentLimit(baseLimits.SupplyCurrentLimit)
				.withSupplyCurrentLowerLimit(baseLimits.SupplyCurrentLowerLimit)
				.withSupplyCurrentLowerTime(baseLimits.SupplyCurrentLowerTime);
		this.minPerMotorAmps = minPerMotorAmps;
		this.maxPerMotorAmps = maxPerMotorAmps;
		this.lastAppliedPerMotorAmps = baseLimits.SupplyCurrentLimit;
	}

	/**
	 * Asynchronously applies a new total subsystem supply-current allowance split evenly across all
	 * motors in this mechanism. Safe to invoke directly from an {@code EnergyBudget} consumer.
	 *
	 * @param totalSubsystemAmps total supply current budget allocated to this mechanism, in amps
	 */
	public void applyTotalLimitAmps(double totalSubsystemAmps) {
		if (!Double.isFinite(totalSubsystemAmps) || motors.length == 0) {
			return;
		}
		double perMotor = Math.clamp(totalSubsystemAmps / motors.length, minPerMotorAmps, maxPerMotorAmps);
		if (Math.abs(perMotor - lastAppliedPerMotorAmps) < 1.0) {
			return;
		}
		lastAppliedPerMotorAmps = perMotor;
		CurrentLimitsConfigs next = new CurrentLimitsConfigs()
				.withStatorCurrentLimitEnable(baseLimits.StatorCurrentLimitEnable)
				.withStatorCurrentLimit(baseLimits.StatorCurrentLimit)
				.withSupplyCurrentLimitEnable(true)
				.withSupplyCurrentLimit(perMotor)
				.withSupplyCurrentLowerLimit(Math.min(perMotor, baseLimits.SupplyCurrentLowerLimit))
				.withSupplyCurrentLowerTime(baseLimits.SupplyCurrentLowerTime);
		kExecutor.execute(() -> {
			for (OverTalonFX motor : motors) {
				motor.getConfigurator().apply(next, 0.05);
			}
		});
	}
}
