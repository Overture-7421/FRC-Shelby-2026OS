package frc.robot.Subsystems.Intake.Rollers;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Voltage;

public class RollerConstants {

	public static Voltage OffVoltage = Volts.of(0.0);
	public static Voltage IntakingVoltage = Volts.of(8);
	public static Voltage OutTakingVoltage = Volts.of(-4);

	public static Voltage CompressingVoltage = Volts.of(2.5);

	public static int motorCanId = 32; // Right, the leader
	public static int MotorCanId2 = 31; // Left, follows the leader inverted

	public static final double GearRatio = 1.0;
}
