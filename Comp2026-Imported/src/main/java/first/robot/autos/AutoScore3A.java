
package first.robot.autos;

import java.util.List;

import org.wpilib.command2.ParallelCommandGroup;
import org.wpilib.command2.SequentialCommandGroup;
import org.wpilib.command2.WaitCommand;

import bline.path.Path;
import first.robot.commands.AcquireFuel;
import first.robot.commands.LaunchFuel;
import first.robot.commands.LogCommand;
import first.robot.commands.StopIntaking;
import first.robot.commands.StopLaunching;
import first.robot.subsystems.Drivetrain;
import first.robot.subsystems.Hopper;
import first.robot.subsystems.Intake;
import first.robot.subsystems.Kicker;
import first.robot.subsystems.Launcher;

/**
 * Auto command that just leaves the starting zone
 */
public class AutoScore3A extends SequentialCommandGroup
{
  /**
   * Autonomous command to:
   * 1 - Leave the starting line
   * 
   * @param bLineAuto
   *          list of auto paths to follow
   * @param drivetrain
   *          swerve drivetrain subsystem
   */
  public AutoScore3A(List<Path> bLineAuto, Drivetrain drivetrain, Intake intake, Hopper hopper, Kicker kicker, Launcher launcher)
  {
    setName("AutoScore3A");

    addCommands(
        // Add Commands here:

        // @formatter:off

        new LogCommand(getName(), "Acquire fuel, score once, acquire fuel again and score"),
        new LogCommand(getName(),"Drive path while acquiring"),
        new ParallelCommandGroup(
            new SequentialCommandGroup(
              new WaitCommand(0.15), //
              drivetrain.getBLinePathBuilder( ).build(bLineAuto.get(0)).withTimeout(7.0)
            ),
            new AcquireFuel(intake, hopper)
          ),

        new LogCommand(getName(),"stop intaking and prime the launcher"),
        new ParallelCommandGroup(
            launcher.getLauncherScoreCommand(),
            new StopIntaking(intake, hopper)
          ),

        new LogCommand(getName(),"Launch fuel"),
        drivetrain.getAutoAlignToHubCommand().withTimeout(1.0),
        new LaunchFuel(intake, hopper, kicker, launcher).withTimeout(3.5),
        new StopLaunching(intake, hopper, kicker, launcher),

        new LogCommand(getName(),"Drive return path while intaking "),
        new ParallelCommandGroup(
            drivetrain.getBLinePathBuilder( ).build(bLineAuto.get(1)).withTimeout(7.0),
            new AcquireFuel(intake,hopper)
          ),
        new ParallelCommandGroup(
            launcher.getLauncherScoreCommand(),
            new StopIntaking(intake, hopper)
          ),

        new LogCommand(getName(),"Launch fuel"),
        drivetrain.getAutoAlignToHubCommand().withTimeout(1.0),
        new LaunchFuel(intake, hopper, kicker, launcher)
        
        // @formatter:on
    );
  }

  @Override
  public boolean runsWhenDisabled( )
  {
    return false;
  }
}
