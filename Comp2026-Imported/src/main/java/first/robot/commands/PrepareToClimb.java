
package first.robot.commands;

import org.wpilib.command2.SequentialCommandGroup;

import first.robot.Constants.INConsts;
import first.robot.subsystems.Climber;
import first.robot.subsystems.Intake;

/**
 * Command to prepare climber to climb
 */
public class PrepareToClimb extends SequentialCommandGroup
{
  /**
   * Group command to prepare the climber to climb the tower
   * 
   * @param intake
   *          intake subsystem
   * @param climber
   *          climber subsystem
   */
  public PrepareToClimb(Intake intake, Climber climber)
  {
    setName("PrepareToClimb");

    addCommands(
        // Add Commands here: 

        // @formatter:off

        new LogCommand(getName(), "Retract intake"), 
        intake.getMoveToAngleCommand(INConsts.INRollerMode.STOP, intake::getStowedAngle),
        
        new LogCommand(getName(), "Extend Climber"), 
        climber.getMoveToPositionCommand(climber::getClimberFullyExtended)
       
        // @formatter:on
    );
  }

  @Override
  public boolean runsWhenDisabled( )
  {
    return false;
  }
}
