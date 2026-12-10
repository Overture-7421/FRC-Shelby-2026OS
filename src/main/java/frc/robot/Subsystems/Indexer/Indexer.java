package frc.robot.Subsystems.Indexer;

import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.hardware.CANrange;
import com.overture.lib.subsystems.CoastRequest;
import com.overture.lib.subsystems.NeutralMode;
import com.overture.lib.subsystems.mechanisms.RollerMechanism;
import com.overture.lib.utils.Logging;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;

/**
 * Shelby's 4-motor fuel indexer built on OvertureLib's {@link RollerMechanism} with dual CANrange
 * hopper/shooter detection and automatic {@code EnergyBudget} current reporting.
 */
public class Indexer extends RollerMechanism {
	protected final CANrange shooterCanRange;
	protected final CANrange hopperCanRange;

	// The hopper sensor is debounced so a single fuel rolling by does not count as
	// a full hopper. The shooter sensor is read straight, a shot has to react fast.
	protected boolean hopperFull;
	protected boolean shooterFull;
	protected final Debouncer debouncer;

	private Voltage target = Volts.of(0.0);

	public Indexer() {
		super(
				Config.builder("Indexer", IndexerConstants.leaderCanId, Constants.RobotConstants.rio)
						.addFollower(IndexerConstants.MotorCanId2, true)
						.addFollower(IndexerConstants.MotorCanId3, true)
						.addFollower(IndexerConstants.MotorCanId4, false)
						.gearRatio(IndexerConstants.GearRatio)
						.inverted(false)
						.neutralMode(NeutralMode.BRAKE)
						.coastRequest(CoastRequest.AUTOMATIC)
						.currentLimitsAmps(80.0, 40.0)
						.minSupplyCurrentPerMotorAmps(10.0)
						.build());

		shooterCanRange = new CANrange(IndexerConstants.shooterCanRangeId, Constants.RobotConstants.rio);
		hopperCanRange = new CANrange(IndexerConstants.hopperCanRangeId, Constants.RobotConstants.rio);
		debouncer = new Debouncer(IndexerConstants.fuelDebouncingTime, DebounceType.kRising);
	}

	public Command setVoltage(Voltage volts) {
		return runOnce(() -> setTarget(volts));
	}

	// What the indexer does when nobody is shooting. It never finishes, it is the
	// default command
	public Command preloadShooter() {
		return run(this::setMotorPreload);
	}

	public void setTarget(Voltage volts) {
		target = volts;
		setVoltage(volts.in(Volts));
	}

	// Creeps the fuel towards the shooter while the hopper has fuel and nothing is
	// waiting at the shooter yet, so the first shot leaves without delay
	public void setMotorPreload() {
		if (isHopperFull() && !isShooterFull()) {
			setTarget(IndexerConstants.preloadVoltage);
		} else {
			setTarget(IndexerConstants.OffVoltage);
		}
	}

	public double getTarget() {
		return target.in(Volts);
	}

	public double getVoltage() {
		return getAppliedVoltage();
	}

	public void updateTelemetry() {
		Logging.logBoolean("/Subsystems/Indexer/HopperFull", isHopperFull(), Logging.Destination.LOG_ONLY);
		Logging.logBoolean("/Subsystems/Indexer/ShooterFull", isShooterFull(), Logging.Destination.LOG_ONLY);
	}

	private boolean isFuelInHopper() {
		return hopperCanRange.getDistance().getValueAsDouble() < IndexerConstants.hopperFuelDistance;
	}

	private boolean isFuelInShooter() {
		return shooterCanRange.getDistance().getValueAsDouble() < IndexerConstants.shooterFuelDistance;
	}

	public boolean isHopperFull() {
		return hopperFull;
	}

	public boolean isShooterFull() {
		return shooterFull;
	}

	@Override
	protected void onPeriodic(double dtSeconds, double timestampSeconds) {
		hopperFull = debouncer.calculate(isFuelInHopper());
		shooterFull = isFuelInShooter();
	}
}
