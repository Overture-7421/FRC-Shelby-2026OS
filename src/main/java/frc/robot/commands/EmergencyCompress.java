package frc.robot.commands;


import org.wpilib.command2.Command;
import frc.robot.Subsystems.Intake.Pivot.Pivot;
import frc.robot.Subsystems.Intake.Pivot.PivotConstants;
import frc.robot.Subsystems.Intake.Rollers.Roller;
import frc.robot.Subsystems.Intake.Rollers.RollerConstants;


public class EmergencyCompress extends Command{

    private final Pivot pivot;
	private final Roller roller;

    public EmergencyCompress(Pivot pivot, Roller roller){
        this.pivot = pivot;
		this.roller = roller;

    }


    @Override
    public void execute(){
        pivot.setMotorSlow(PivotConstants.States.Closed);
        roller.setTarget(RollerConstants.CompressingVoltage);
    }

    @Override
    public void end(boolean interrupted){
        pivot.setMotor(PivotConstants.States.Open);
        roller.setTarget(RollerConstants.OffVoltage);
    }


}
