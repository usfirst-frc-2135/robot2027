//
// Hopper Subsystem - takes in Notes and delivers them to the other subsystems
//
// The hopper is composed of one motorized mechanism: a roller.
//
package first.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;

import first.robot.Constants;
import first.robot.Constants.Ports;
import first.robot.Constants.HPConsts.HPRollerMode;
import first.robot.lib.phoenix.CTREConfigs;
import first.robot.lib.phoenix.PhoenixUtil;

import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.bus.CANPort;

/****************************************************************************
 * 
 * Hopper subsystem to control the hopper roller mechanism and provide command factories
 */
public class Hopper extends SubsystemBase
{
  // Constants
  private static final String   kName               = "Hopper";

  private static final double   kRollerSpeedAcquire = 0.6;     // Motor direction for positive input
  private static final double   kRollerSpeedExpel   = -0.4;
  private static final double   kPulseModeDuration  = 0.5;

  // Declare device objects
  private final TalonFX         m_rollerMotor       = new TalonFX(Ports.kCANID_HopperRoller, new CANBus(CANPort.CAN_S0));

  // Alerts
  private final Alert           m_rollerAlert       =
      new Alert("hopperRoller", String.format("%s: Roller motor init failed!", getName( )), Level.HIGH);

  // Simulation objects
  private final TalonFXSimState m_rollerMotorSim    = m_rollerMotor.getSimState( );
  private final Timer           m_pulseTimer        = new Timer( );

  // Declare module variables

  // Roller variables
  private boolean               m_rollerValid;        // Health indicator for motor 
  private HPRollerMode          m_rollerMode        = HPRollerMode.STOP;
  private boolean               m_pulseMode         = false;

  // Network tables publisher objects

  /****************************************************************************
   * 
   * Constructor
   */
  public Hopper( )
  {
    setName(kName);

    // Roller motor init
    m_rollerValid =
        PhoenixUtil.getInstance( ).talonFXInitialize(m_rollerMotor, kName + "Roller", CTREConfigs.hopperRollerFXConfig( ));

    m_rollerAlert.set(!m_rollerValid);

    initDashboard( );
    initialize( );
  }

  /****************************************************************************
   * 
   * Periodic actions that run every scheduler loop time (20 msec)
   */
  @Override
  public void periodic( )
  {
    // This method will be called once per scheduler run

    // Update network table publishers

    if (!m_rollerValid)
      return;

    // If roller mode is ACQUIRE and pulse mode is active
    if (m_rollerMode == HPRollerMode.ACQUIRE && m_pulseMode)
    {
      // For the first half-second acquire, then reverse to expel for pulsing behavior
      m_rollerMotor
          .setThrottle((getMantissa(m_pulseTimer.get( )) < kPulseModeDuration) ? kRollerSpeedAcquire : kRollerSpeedExpel);
    }
    else if (m_rollerMode == HPRollerMode.ACQUIRE && !m_pulseMode)
    {
      m_rollerMotor.setThrottle(kRollerSpeedAcquire);
    }
  }

  /****************************************************************************
   * 
   * Periodic actions that run every scheduler loop time (20 msec) during simulation
   */
  @Override
  public void simulationPeriodic( )
  {
    // This method will be called once per scheduler run during simulation
    // NOTE: Hopper roller simulation is intentionally lightweight. This is a simple, lightly loaded
    // roller, so we mirror commanded output into simulated sensor state without a detailed mechanical plant model.

    // Set input motor voltage from the motor setting
    m_rollerMotorSim.setSupplyVoltage(RobotController.getInputVoltage( ));

    // No detailed plant update here by design.

    // Finally, set simulated sensor readings for the roller motor
    m_rollerMotorSim.setRawRotorPosition(
        (Constants.kKrakenX60 / Constants.kSecsPerMin / Constants.kSampleFreq) * m_rollerMotor.getThrottle( ));
    m_rollerMotorSim.setRotorVelocity((Constants.kKrakenX60 / Constants.kSecsPerMin) * m_rollerMotor.getThrottle( ));

    // Battery loading from this roller is intentionally omitted in sim.

  }

  /****************************************************************************
   * 
   * Initialize dashboard widgets
   */
  private void initDashboard( )
  {

  }

  // Put methods for controlling this subsystem here. Call these from Commands.

  /****************************************************************************
   * 
   * Initialize subsystem during robot mode changes
   */
  public void initialize( )
  {
    setRollerMode(HPRollerMode.STOP);
  }

  /****************************************************************************
   * 
   * Write out hardware faults and reset sticky faults
   */
  public void printFaults( )
  {
    if (!m_rollerValid)
    {
      DataLogManager.log(String.format("%s: printFaults() skipped; roller is invalid", getName( )));
      return;
    }

    PhoenixUtil.getInstance( ).talonFXPrintFaults(m_rollerMotor, kName + "Roller");

    m_rollerMotor.clearStickyFaults( );
  }

  /***************************************************************************
   * PRIVATE HELPERS
   ***************************************************************************/

  /****************************************************************************
   * 
   * Set roller speed based on requested mode
   * 
   * @param mode
   *          requested speed
   */
  private void setRollerMode(HPRollerMode mode)
  {
    if (!m_rollerValid)
    {
      m_rollerMode = HPRollerMode.STOP;
      return;
    }

    double output = 0.0;

    if (mode == HPRollerMode.UNCHANGED)
    {
      DataLogManager
          .log(String.format("%s: Roller mode is unchanged - %s (%.3f)", getName( ), mode, m_rollerMotor.getThrottle( )));
    }
    else
    {
      m_pulseTimer.restart( );
      switch (mode)
      {
        default :
          DataLogManager.log(String.format("%s: Roller mode is invalid: %s", getName( ), mode));
        case STOP :
          m_pulseMode = false;
          output = 0.0;

          break;
        case ACQUIRE :
          output = kRollerSpeedAcquire;
          break;
        case EXPEL :
          output = kRollerSpeedExpel;
          break;
      }

      DataLogManager.log(String.format("%s: Roller mode is now - %s", getName( ), mode));
      m_rollerMotor.setThrottle(output);
    }
    m_rollerMode = mode;
  }

  /****************************************************************************
   * 
   * Return the mantissa of a floating point (double) value
   * 
   * @param num
   *          number to return mantissa for
   * @return decimal mantissa with integer remove
   */
  private double getMantissa(double num)
  {
    double numInt = Math.floor(num);
    return num - numInt;
  }

  /***************************************************************************
   * PUBLIC HELPERS
   ***************************************************************************/

  /****************************************************************************
   * 
   * Update the pulse mode value for external control of motor pulsing
   * 
   * @param mode
   *          requested pulse-mode state
   */
  public void setPulseMode(boolean mode)
  {
    m_pulseMode = mode;
    DataLogManager.log(String.format("%s: Set PULSE MODE: %s", getName( ), mode));
  }

  /***************************************************************************
   * COMMAND FACTORIES
   ***************************************************************************/

  /****************************************************************************
   * 
   * Create hopper roller mode command
   * 
   * @param mode
   *          roller mode to apply
   * @return instant command that sets hopper roller mode
   */
  public Command getRollerModeCommand(HPRollerMode mode)
  {
    return new InstantCommand(                          // Command with all phases declared
        ( ) -> setRollerMode(mode),                     // Init method
        this                                            // Subsystem required
    );
  }

}
