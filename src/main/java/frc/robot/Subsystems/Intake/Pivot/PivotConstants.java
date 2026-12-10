package frc.robot.Subsystems.Intake.Pivot;

import static org.wpilib.units.Units.*;

import org.wpilib.units.AngularAccelerationUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Velocity;

public class PivotConstants {

	protected class Control {

		protected static double kP = 200.0;
		protected static double kV = 4.8;

		protected static AngularAcceleration AccelerationLimit = RotationsPerSecondPerSecond.of(11.1);
		protected static AngularVelocity CruiseVelocity = RotationsPerSecond.of(2.29);
		public static double CompressSpeedScale = 1.0 / 3.0;
		public static double CompressAccelScale = 1.0 / 4.0;
		protected static Velocity<AngularAccelerationUnit> JerkLimit = RadiansPerSecondPerSecond.per(Second).of(0);

		protected static Angle AcceptedError = Degrees.of(1);
		protected static Angle EncoderOffSet = Rotations.of(0.125244140625);

	}

	public class States {

		public static Angle Open = Degree.of(114);
		public static Angle Closed = Degree.of(5);

	}

	public static int motorCanId = 29;
	public static int CCCanId = 30;

	public static final double RotorToSensorRatio = 40.0;
}
