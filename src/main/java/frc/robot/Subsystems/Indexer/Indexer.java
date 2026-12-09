package frc.robot.Subsystems.Indexer;

import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.controls.VoltageOut;
import com.overture.lib.motorcontrollers.OverTalonFX;
import com.ctre.phoenix6.hardware.CANrange;
import edu.wpi.first.units.measure.Voltage;
import com.overture.lib.utils.Logging;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import com.overture.lib.energy.MechanismCurrentLimiter;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;


public class Indexer extends SubsystemBase{

    protected OverTalonFX indexerMotorLead;
    protected OverTalonFX indexerMotor2;
    protected OverTalonFX indexerMotor3;
    protected OverTalonFX indexerMotor4;
    private final MechanismCurrentLimiter currentLimiter;

    protected CANrange shooterCanRange;
    protected CANrange hopperCanRange;

	// The hopper sensor is debounced so a single fuel rolling by does not count as
	// a full hopper. The shooter sensor is read straight, a shot has to react fast.
	protected boolean hopperFull;
	protected boolean shooterFull;
	protected Debouncer debouncer;

	private Voltage target = Volts.of(0.0);

	private VoltageOut voltageRequest = new VoltageOut(0.0);

    public Indexer() {
        indexerMotorLead = new OverTalonFX(IndexerConstants.motorConfig(), IndexerConstants.leaderCanId, Constants.RobotConstants.rio);    
        indexerMotor2 = new OverTalonFX(IndexerConstants.motorConfig(), IndexerConstants.MotorCanId2, Constants.RobotConstants.rio);
        indexerMotor3 = new OverTalonFX(IndexerConstants.motorConfig(), IndexerConstants.MotorCanId3, Constants.RobotConstants.rio);
        indexerMotor4 = new OverTalonFX(IndexerConstants.motorConfig(), IndexerConstants.MotorCanId4, Constants.RobotConstants.rio);

        shooterCanRange = new CANrange(IndexerConstants.shooterCanRangeId, Constants.RobotConstants.rio);
        hopperCanRange = new CANrange(IndexerConstants.hopperCanRangeId, Constants.RobotConstants.rio);
		debouncer = new Debouncer(IndexerConstants.fuelDebouncingTime, DebounceType.kRising);
        
        indexerMotor2.setFollow(IndexerConstants.leaderCanId, true);
        indexerMotor3.setFollow(IndexerConstants.leaderCanId, true);
        indexerMotor4.setFollow(IndexerConstants.leaderCanId, false);
        currentLimiter = new MechanismCurrentLimiter(
                IndexerConstants.motorConfig().CurrentLimits, 10.0, 40.0,
                indexerMotorLead, indexerMotor2, indexerMotor3, indexerMotor4);
    }

	/**
	 * Asynchronously updates the 4-motor indexer supply-current cap for {@code EnergyBudget}.
	 *
	 * @param totalSubsystemAmps total supply current allowance for all 4 indexer motors, in amps
	 */
	public void setSupplyCurrentLimitAmps(double totalSubsystemAmps) {
		currentLimiter.applyTotalLimitAmps(totalSubsystemAmps);
	}

	public Command setVoltage(Voltage volts) {
		return runOnce(() -> {
			setTarget(volts);
		});
	}

	// What the indexer does when nobody is shooting. It never finishes, it is the
	// default command
	public Command preloadShooter() {
		return run(() -> {
			setMotorPreload();
		});
	}

	public void setTarget(Voltage volts) {
		target = volts;
		indexerMotorLead.setControl(voltageRequest.withOutput(target));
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
		return indexerMotorLead.getMotorVoltage().getValueAsDouble();
	}

	public void updateTelemetry() {
		Logging.logBoolean("/Subsystems/Indexer/HopperFull", isHopperFull(), Logging.Destination.LOG_ONLY);
		Logging.logBoolean("/Subsystems/Indexer/ShooterFull", isShooterFull(), Logging.Destination.LOG_ONLY);
	}

	private boolean isFuelInHopper(){
		return hopperCanRange.getDistance().getValueAsDouble() < IndexerConstants.hopperFuelDistance;
	}

	private boolean isFuelInShooter(){
		return shooterCanRange.getDistance().getValueAsDouble() < IndexerConstants.shooterFuelDistance;
	}
	
	public boolean isHopperFull(){
		return hopperFull;
	}

	public boolean isShooterFull(){
		return shooterFull;
	}

	@Override
	public void periodic() {
		hopperFull = debouncer.calculate(isFuelInHopper());
		shooterFull = isFuelInShooter();
	}

}
