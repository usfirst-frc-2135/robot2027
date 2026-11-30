
//
// Match Shift class - Manage match shift timing during a match and provide LED and rumble feedback
//
package first.robot.lib;

import static org.wpilib.units.Units.Seconds;

import java.util.Optional;

import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.DataLogManager;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;

import first.robot.Constants;
import first.robot.Constants.LEDConsts.ANIMATION;
import first.robot.Constants.LEDConsts.COLOR;

/****************************************************************************
 * 
 * MatchShift class library to manage the shift timing and provide LED and rumble feedback
 */
public class MatchShift
{
  // Constants
  enum ShiftState
  {
    UNINITIALIZED,  // Initial state before teleopInit() is called
    NORMAL,         //  
    SLOWWARN,       // 10 seconds remaining in shift - slow flashing
    FASTWARN        // 3 seconds remaining in shift - fast flashing
  }

  // Member objects
  private final String   m_name          = "MatchShift";
  private HID            m_hid;
  private LED            m_led;
  private int            m_prevShiftTime = 0;
  private ShiftState     m_shiftState    = ShiftState.UNINITIALIZED;

  private TelemetryTable m_matchTime     = Telemetry.getTable("Match");
  private TelemetryTable m_shiftTime     = Telemetry.getTable("Match");

  /****************************************************************************
   * 
   * Constructor
   * 
   * @param hid
   *          HID object to initialize
   * @param led
   *          LED object to initialize
   */
  public MatchShift(HID hid, LED led)
  {
    m_hid = hid;
    m_led = led;

    initDashboard( );
    initialize( );
  }

  /****************************************************************************
   * 
   * Use currentShiftIsOurs() to determine if this is our shift
   * 
   * @param animation
   *          LED animation to apply
   * @param rate
   *          Flashing frequency
   */
  private void setLEDForCurrentShift(ANIMATION animation, double rate)
  {
    COLOR color = COLOR.OFF;
    double currentMatchTime = Math.floor(MatchState.getMatchTime( ));

    if (isCurrentShiftEndgame(currentMatchTime))
    {
      color = COLOR.YELLOW;
    }
    else
    {
      color = isHubActive(currentMatchTime) ? COLOR.GREEN : COLOR.RED;
    }
    m_led.setLEDs(color, animation, rate);
  }

  /****************************************************************************
   * 
   * Periodic actions that run every scheduler loop time (20 msec)
   */
  public void periodic( )
  {
    // This method will be called once per scheduler run

    double matchTime = MatchState.getMatchTime( );

    int shiftTime = timeLeftInShiftSeconds(matchTime);

    m_matchTime.log("MatchTime", matchTime);

    // If in Teleop and shift time has ticked down one count

    if (RobotState.isTeleopEnabled( ))
    {
      // shiftTime counts down as an integer

      if (shiftTime != m_prevShiftTime)
      {
        // Do the correct action based on the remaining time in the shift
        switch (shiftTime)
        {
          case 10 :  // At 10 seconds remaining
            // Start rumble
            CommandScheduler.getInstance( )
                .schedule(m_hid.getHIDRumbleDriverCommand(Constants.kRumbleOn, Seconds.of(1.0), Constants.kRumbleIntensity));
            CommandScheduler.getInstance( )
                .schedule(m_hid.getHIDRumbleOperatorCommand(Constants.kRumbleOn, Seconds.of(1.0), Constants.kRumbleIntensity));
            // Set LEDs to first warning - slow flashing @ 0.5 cycle
            setLEDForCurrentShift(ANIMATION.STROBE, 2.0);
            m_shiftState = ShiftState.SLOWWARN;
            break;
          case 9 :
          case 8 :
          case 7 :
          case 6 :
          case 5 :
          case 4 :
            break;
          case 3 :  // At 3 seconds remaining
            // Set LEDs to final warning - fast flashing at 0.25 cycle
            setLEDForCurrentShift(ANIMATION.STROBE, 8.0);
            m_shiftState = ShiftState.FASTWARN;
            break;
          case 2 :
          case 1 :
            break;
          case 0 :
          default :
            if (m_shiftState != ShiftState.NORMAL)
            {
              setLEDForCurrentShift(ANIMATION.SOLID, 0.0);
              m_shiftState = ShiftState.NORMAL;
            }
            break;
        }
        m_prevShiftTime = shiftTime;  // Update saved value, so this code only runs when the ticks change
      }
    }
    else
    {
      shiftTime = 0;
    }
    m_shiftTime.log("ShiftTime", shiftTime);

  }

  /****************************************************************************
   * 
   * Periodic actions that run every scheduler loop time (20 msec) during simulation
   */
  public void simulationPeriodic( )
  {
    // This method will be called once per scheduler run during simulation
  }

  /****************************************************************************
   * 
   * Initialize dashboard widgets
   */
  private void initDashboard( )
  {
    // Initialize dashboard widgets

    m_shiftTime.log("ShiftTime", 0.0);
  }

  // Put methods for controlling this class here. Call these from Commands.

  /****************************************************************************
   * 
   * Initialize class during robot mode changes
   */
  public void initialize( )
  {
    DataLogManager.log(String.format("%s: Subsystem initialized!", m_name));
  }

  public void teleopInit( )
  {
    setLEDForCurrentShift(ANIMATION.SOLID, 0.0);
    m_shiftState = ShiftState.NORMAL;
  }

  /***************************************************************************
   * PRIVATE HELPERS
   ***************************************************************************/

  /***************************************************************************
   * PUBLIC HELPERS
   ***************************************************************************/

  /****************************************************************************
   * 
   * Return if the robot is on the requested alliance
   * 
   * @return true if robot is on Blue alliance
   */
  public static boolean isBlue( )
  {
    return MatchState.getAlliance( ).orElse(Alliance.RED) == Alliance.BLUE;
  }

  /**
   * @return true if robot is on Red alliance
   */
  public static boolean isRed( )
  {
    return !isBlue( );
  }

  /****************************************************************************
   * 
   * Return if Blue alliance won the auto period
   * 
   * @return true if Blue alliance won auto
   */
  public static boolean blueWonAuto( )
  {
    // Get the game data
    Optional<String> matchInfo = MatchState.getGameData( );
    if (matchInfo.isPresent( ) && matchInfo.get( ).length( ) > 0)
    {
      return matchInfo.get( ).charAt(0) == 'B';
    }
    // Safe default if data isn't ready yet
    return false;
  }

  /****************************************************************************
   * 
   * Return the time left in each shift
   * 
   * @param currentMatchTime
   *          current Match time in seconds (countdown)
   * @return time remaining in the current shift
   */
  public static int timeLeftInShiftSeconds(double currentMatchTime)
  {
    if (currentMatchTime >= 140)
    {
      return (int) (currentMatchTime - 140);  // Autonomous
    }
    else if (currentMatchTime >= 130 && currentMatchTime <= 140)
    {
      return (int) (currentMatchTime - 130);  // Transition
    }
    else if (currentMatchTime >= 105 && currentMatchTime <= 130)
    {
      return (int) (currentMatchTime - 105);  // First odd shift
    }
    else if (currentMatchTime >= 80 && currentMatchTime <= 105)
    {
      return (int) (currentMatchTime - 80);   // First even shift
    }
    else if (currentMatchTime >= 55 && currentMatchTime <= 80)
    {
      return (int) (currentMatchTime - 55);   // Last odd shift
    }
    else if (currentMatchTime >= 30 && currentMatchTime <= 55)
    {
      return (int) (currentMatchTime - 30);   // Last even shift
    }
    else
    {
      return (int) currentMatchTime;          // End game
    }
  }

  /****************************************************************************
   * 
   * Return if the hub is active
   * 
   * @param matchTime
   *          current match time in seconds
   * @return true if shift has the hub active
   */
  public static boolean isHubActive(double matchTime)
  {
    boolean isAllianceShift = (isBlue( ) && blueWonAuto( )) || (isRed( ) && !blueWonAuto( ));

    if (matchTime > 105 && matchTime <= 130)     // Shift 1 - inactive if our alliance won auto
    {
      return (isAllianceShift) ? false : true;
    }
    else if (matchTime > 80 && matchTime <= 105)  // Shift 2 - active if our alliance won auto
    {
      return (isAllianceShift) ? true : false;
    }
    else if (matchTime > 55 && matchTime <= 80)   // Shift 3 - inactive if our alliance won auto
    {
      return (isAllianceShift) ? false : true;
    }
    else if (matchTime > 30 && matchTime <= 55)   // Shift 4 - active if our alliance won auto
    {
      return (isAllianceShift) ? true : false;
    }
    else
    {
      return true;                                // Transition and endgame - hub always active
    }
  }

  /****************************************************************************
   * 
   * Return if the current shift is endgame
   * 
   * @return true if shift endgame
   */
  public static boolean isCurrentShiftEndgame(double matchTime)
  {
    return matchTime <= 30;
  }

  /***************************************************************************
   * COMMAND FACTORIES
   ***************************************************************************/

}
