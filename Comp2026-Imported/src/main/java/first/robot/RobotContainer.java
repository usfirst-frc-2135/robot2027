// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;

import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.ParallelCommandGroup;
import org.wpilib.command2.SequentialCommandGroup;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.MathUtil;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearVelocity;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;
import first.robot.Constants.KKConsts;
import first.robot.Constants.KKConsts.KKRollerMode;
import first.robot.commands.AcquireFuel;
import first.robot.commands.ClimbTower;
import first.robot.commands.ExpelFuel;
import first.robot.commands.LaunchFuel;
import first.robot.commands.LogCommand;
import first.robot.commands.PrepareToClimb;
import first.robot.commands.RetractIntake;
import first.robot.commands.StopIntaking;
import first.robot.commands.StopLaunching;
import first.robot.generated.TunerConstants;
import first.robot.lib.AutonomousSelection;
import first.robot.lib.HID;
import first.robot.lib.LED;
import first.robot.lib.VisionAimController;
import first.robot.lib.MatchShift;
import first.robot.lib.Vision;
import first.robot.subsystems.Climber;
import first.robot.subsystems.Drivetrain;
import first.robot.subsystems.Hopper;
import first.robot.subsystems.Intake;
import first.robot.subsystems.Kicker;
import first.robot.subsystems.Launcher;
import first.robot.subsystems.Power;
import first.robot.subsystems.SwerveTelemetry;

/****************************************************************************
 * 
 * This class is where the bulk of the robot is declared. Since Command-based is a "declarative"
 * paradigm, very little robot logic should actually be handled in the Robot periodic methods (other
 * than the scheduler calls). Instead, the structure of the robot (including subsystems, commands,
 * and button mappings) should be declared here.
 */
public class RobotContainer
{
  // Gamepad controllers
  private static final CommandXboxController          m_driverPad     = new CommandXboxController(Constants.kDriverPad);
  private static final CommandXboxController          m_operatorPad   = new CommandXboxController(Constants.kOperatorPad);

  private static final LinearVelocity                 kMaxSpeed       = TunerConstants.kSpeedAt12Volts;       // Maximum top speed
  private static final AngularVelocity                kMaxAngularRate = RotationsPerSecond.of(1.0); // Max 1.0 rot per second
  private static final double                         kSlowSwerve     = 0.30;                                 // Throttle max swerve velocities for finer control
  private static final double                         kHeadingKp      = 6.0;
  private static final double                         kHeadingKi      = 0.0;
  private static final double                         kHeadingKd      = 0.0;

  // Setting up bindings for necessary control of the swerve drive platform
  private final SwerveRequest.FieldCentric            drive           = new SwerveRequest.FieldCentric( ) //
      .withDeadband(kMaxSpeed.times(0.1))                 //
      .withRotationalDeadband(kMaxAngularRate.times(0.1)) //
      .withDriveRequestType(DriveRequestType.OpenLoopVoltage);       // We want field-centric driving in open loop
  private final SwerveRequest.SwerveDriveBrake        brake           = new SwerveRequest.SwerveDriveBrake( );
  private final SwerveRequest.FieldCentricFacingAngle facing          = new SwerveRequest.FieldCentricFacingAngle( )  //
      .withDeadband(kMaxSpeed.times(0.1))                 //
      .withRotationalDeadband(kMaxAngularRate.times(0.1)) //
      .withDriveRequestType(DriveRequestType.OpenLoopVoltage);       // We want field-centric driving in open loop
  @SuppressWarnings("unused")
  private final SwerveRequest.PointWheelsAt           point           = new SwerveRequest.PointWheelsAt( );
  private final SwerveRequest.RobotCentric            aim             = new SwerveRequest.RobotCentric( );
  private final SwerveRequest.Idle                    idle            = new SwerveRequest.Idle( );
  @SuppressWarnings("unused")
  private final SwerveRequest.RobotCentric            forwardStraight = new SwerveRequest.RobotCentric( )     //
      .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

  // Utility classes for LED and HID controls
  private final SwerveTelemetry                       logger          = new SwerveTelemetry(kMaxSpeed.in(MetersPerSecond));

  private final LED                                   m_led           = new LED( );                   // Create an LED subsystem to manage the LED strip
  private final HID                                   m_hid           = new HID(m_driverPad.getHID( ), m_operatorPad.getHID( ));  // Create a human interface device (HID) object to manage the gamepads
  private final MatchShift                            m_matchShift    = new MatchShift(m_hid, m_led); // Create a match phase object to track the current match phase
  private final Vision                                m_vision        = new Vision( );                // Create a vision subsystem to manage the cameras
  private final VisionAimController                   m_visionAim     = new VisionAimController( );   // Create a vision aiming controller to calculate proportional chassis velocities for aiming and ranging

  // These subsystems may use classes defined above and must be created afterward
  private final Power                                 m_power         = new Power( );

  private final Drivetrain                            m_drivetrain    = new Drivetrain(m_vision);
  private final Intake                                m_intake        = new Intake( );
  private final Hopper                                m_hopper        = new Hopper( );
  private final Kicker                                m_kicker        = new Kicker( );
  private final Launcher                              m_launcher      = new Launcher( );
  private final Climber                               m_climber       = new Climber( );

  private final AutonomousSelection                   m_autonomousSelection;

  /****************************************************************************
   * 
   * The main container for the robot. Contains subsystems, OI devices, and commands.
   *
   * @param robot
   *          robot that constructs and owns this container; currently unused by container logic
   */
  public RobotContainer(Robot robot)
  {
    m_autonomousSelection = new AutonomousSelection(m_drivetrain, m_intake, m_hopper, m_kicker, m_launcher);

    // Configure the swerve facing PID controller for field-centric facing requests
    facing.HeadingController = new PhoenixPIDController(kHeadingKp, kHeadingKi, kHeadingKd);    // Swerve steer PID for facing swerve request
    facing.HeadingController.enableContinuousInput(-180.0, 180.0);

    m_autonomousSelection.addDashboardWidgets( ); // Add autonomous dashboard widgets
    addDashboardWidgets( );                       // Add other dashboard widgets for commands
    configureDriverTriggers(m_driverPad);         // Configure driver controller buttons and triggers
    configureOperatorTriggers(m_operatorPad);     // Configure operator controller buttons and triggers
    initDefaultCommands( );                       // Initialize subsystem default commands
  }

  /****************************************************************************
   * 
   * Create general dashboard widgets for commands and subsystems
   */
  private void addDashboardWidgets( )
  {
    // Network tables publisher objects

    Tunables.publish("ResetFaults", new InstantCommand(( ) ->
    {
      m_led.printFaults( );
      m_power.printFaults( );

      // m_drivetrain.printFaults( );
      m_intake.printFaults( );
      m_hopper.printFaults( );
      m_kicker.printFaults( );
      m_launcher.printFaults( );
      m_climber.printFaults( );
    }));

  }

  /****************************************************************************
   *
   * Driver XBOX Controller Assignments
   */
  private void configureDriverTriggers(CommandXboxController driverPad)
  {
    //
    // Driver - A, B, X, Y
    // 
    driverPad.a( ).whileTrue(m_drivetrain.getAutoAlignToHubCommand( ));                           // Align to hub using known pose and swerve drive odometry
    driverPad.b( ).whileTrue(m_drivetrain.applyRequest(( ) ->                                     // Align to vision target with proportional swerve drive control
    {
      VisionAimController.Output output = m_visionAim.calculate(m_vision.getFrontTarget( ), kMaxSpeed, kMaxAngularRate);

      return aim.withVelocityX(output.linearVelocity( ))  // Drive forward with negative Y (forward)
          .withVelocityY(0.0)                // Drive left with negative X (left)
          .withRotationalRate(output.angularVelocity( )); // Drive counterclockwise with negative X (left)
    })                                                    //
        .withName("VisionTargettingCommand"));      //

    driverPad.x( ).whileTrue(m_drivetrain.applyRequest(( ) -> brake));                            // Brake the drivetrain to hold position (wheels in X configuration)
    driverPad.y( ).whileTrue(m_drivetrain.applyRequest(( ) -> drive                               // Drive slow mode - Note: left lower paddle!
        .withVelocityX(kMaxSpeed.times(kSlowSwerve).times(-m_driverPad.getLeftY( )))              // Drive forward with negative Y (forward)
        .withVelocityY(kMaxSpeed.times(kSlowSwerve).times(-m_driverPad.getLeftX( )))              // Drive left with negative X (left)
        .withRotationalRate(kMaxAngularRate.times(kSlowSwerve).times(-m_driverPad.getRightX( )))  // Drive counterclockwise with negative X (left)
    )                                                                                             //
        .withName("SlowSwerveMModeCommand"));

    //
    // Driver - Bumpers, start, back, view, menu
    //
    driverPad.leftBumper( ).onTrue(new ExpelFuel(m_intake, m_hopper, m_kicker));                  // Expel fuel from the robot using intake, hopper, and kicker
    driverPad.leftBumper( ).onFalse(new ParallelCommandGroup(                                     // Stop expelling fuel and stop intake and kicker
        new StopIntaking(m_intake, m_hopper),                       //
        m_kicker.getRollerModeCommand(KKRollerMode.STOP)            //
    ));
    driverPad.rightBumper( ).onTrue(new SequentialCommandGroup(                                   // Acquire fuel using intake, hopper and prime the launcher
        m_kicker.getRollerModeCommand(KKConsts.KKRollerMode.STOP),  //
        m_launcher.getLauncherPrimedCommand( ),                     //
        new AcquireFuel(m_intake, m_hopper)));                      //
    driverPad.rightBumper( ).onFalse(new StopIntaking(m_intake, m_hopper));                       // Stop acquiring fuel and stop intake and kicker

    driverPad.view( ).onTrue(new LogCommand("driverPad", "view"));                    // (unused) Log the view button press
    driverPad.menu( ).onTrue(m_drivetrain.runOnce(( ) -> m_drivetrain.seedFieldCentric( )));      // Seed the drivetrain's field-centric pose with the current odometry pose

    //
    // Driver - POV buttons
    //
    driverPad.dpadUp( ).onTrue(new PrepareToClimb(m_intake, m_climber));                          // Prepare the robot to climb by retracting the intake and extending the climber
    driverPad.dpadRight( ).onTrue(new ClimbTower(m_climber));                                     // Climb the tower using the climber subsystem
    driverPad.dpadDown( ).whileTrue(m_drivetrain.applyRequest(( ) -> facing                       // Rotate the robot to point backwards using field-centric facing request
        .withVelocityX(kMaxSpeed.times(-driverPad.getLeftY( )))               //
        .withVelocityY(kMaxSpeed.times(-driverPad.getLeftX( )))               //
        .withTargetDirection(Rotation2d.fromDegrees(-180.0))));               //
    driverPad.dpadLeft( ).onTrue(new LogCommand("driverPad", "DPAD:left"));           // (unused) Log the left DPAD button press

    //
    // Driver Left/Right Trigger, Left/Right Stick
    //
    driverPad.leftTrigger(Constants.kTriggerThreshold).onTrue(new RetractIntake(m_intake, m_hopper));         // Retract the intake and stop the hopper when the left trigger is pressed
    // driverPad.leftTrigger(Constants.kTriggerThreshold).onFalse(new StopIntaking(m_intake, m_hopper));      // Stop retracting the intake and stop the hopper when the left trigger is released
    driverPad.rightTrigger(Constants.kTriggerThreshold).onTrue(new LaunchFuel(m_intake, m_hopper, m_kicker, m_launcher));     // Launch fuel using the intake, hopper, kicker, and launcher when the right trigger is pressed
    driverPad.rightTrigger(Constants.kTriggerThreshold).onFalse(new StopLaunching(m_intake, m_hopper, m_kicker, m_launcher)); // Stop launching fuel and stop the intake, hopper, and kicker when the right trigger is released

    driverPad.leftStick( ).onTrue(new LogCommand("driverPad", "left stick"));         // (unused) Log the left stick button press
    driverPad.rightStick( ).onTrue(new LogCommand("driverPad", "right stick"));       // (unused) Log the right stick button press
  }

  /****************************************************************************
   *
   * Operator XBOX Controller Assignments
   */
  private void configureOperatorTriggers(CommandXboxController operPad)
  {
    //
    // Operator - A, B, X, Y
    //
    operPad.a( ).onTrue(Commands.runOnce(( ) -> m_launcher.decrementTeleopRPM( )));               // Decrease the launcher RPM by one step when the A button is pressed
    operPad.b( ).onTrue(Commands.runOnce(( ) -> m_launcher.incrementTeleopRPM( )));               // Increase the launcher RPM by one step when the B button is pressed

    operPad.x( ).onTrue(Commands.runOnce(( ) -> m_hopper.setPulseMode(operPad.getController( ).getXButtonPressed( ))));   // Toggle the hopper pulse mode when the X button is pressed (enable)
    operPad.x( ).onFalse(Commands.runOnce(( ) -> m_hopper.setPulseMode(operPad.getController( ).getXButtonPressed( ))));  // Toggle the hopper pulse mode when the X button is released (disable)
    operPad.y( ).onTrue(m_launcher.getLauncherStopCommand( ));                                    // Stop the launcher when the Y button is pressed

    //
    // Operator - Bumpers, start, back, view menu
    //
    operPad.leftBumper( ).onTrue(new ExpelFuel(m_intake, m_hopper, m_kicker));                    // Expel fuel from the robot using intake, hopper, and kicker
    operPad.leftBumper( ).onFalse(new ParallelCommandGroup(                                       //  Stop expelling fuel and stop intake and kicker          
        new StopIntaking(m_intake, m_hopper),                       //
        m_kicker.getRollerModeCommand(KKRollerMode.STOP)            //
    ));
    operPad.rightBumper( ).onTrue(new SequentialCommandGroup(                                     // Acquire fuel using intake, hopper and prime the launcher
        m_kicker.getRollerModeCommand(KKConsts.KKRollerMode.STOP),  //
        m_launcher.getLauncherPrimedCommand( ),                     //
        new AcquireFuel(m_intake, m_hopper)));                      //
    operPad.rightBumper( ).onFalse(new StopIntaking(m_intake, m_hopper));                         // Stop acquiring fuel and stop intake and kicker

    operPad.view( ).toggleOnTrue(m_climber.getJoystickCommand(( ) -> getClimberAxis( )));         // Manual mode for the climber with the left stick Y axis
    operPad.menu( ).toggleOnTrue(m_intake.getJoystickCommand(( ) -> getIntakeRotaryAxis( )));     // Manual mode for the intake with the right stick X axis

    //
    // Operator - POV buttons
    //
    operPad.dpadUp( ).onTrue(new PrepareToClimb(m_intake, m_climber));                            // Prepare the robot to climb by retracting the intake and extending the climber
    operPad.dpadRight( ).onTrue(new ClimbTower(m_climber));                                       // Climb the tower using the climber subsystem
    operPad.dpadDown( ).onTrue(new LogCommand("operatorPad", "DPAD:down"));           // (unused) Log the down DPAD button press
    operPad.dpadLeft( ).onTrue(new LogCommand("operatorPad", "DPAD:left"));           // (unused) Log the left DPAD button press

    //
    // Operator Left/Right Trigger, Left/Right Stick
    //
    operPad.leftTrigger(Constants.kTriggerThreshold).onTrue(new RetractIntake(m_intake, m_hopper));         // Retract the intake and stop the hopper when the left trigger is pressed
    // operatorPad.leftTrigger(Constants.kTriggerThreshold).onFalse(new StopIntaking(m_intake, m_hopper));  // Stop retracting the intake and stop the hopper when the left trigger is released
    operPad.rightTrigger(Constants.kTriggerThreshold).onTrue(new LaunchFuel(m_intake, m_hopper, m_kicker, m_launcher));     // Launch fuel using the intake, hopper, kicker, and launcher when the right trigger is pressed
    operPad.rightTrigger(Constants.kTriggerThreshold).onFalse(new StopLaunching(m_intake, m_hopper, m_kicker, m_launcher)); // Stop launching fuel and stop the intake, hopper, and kicker when the right trigger is released

    operPad.leftStick( ).toggleOnTrue(new LogCommand("operPad", "left stick"));       // (unused) Log the left stick button press
    operPad.rightStick( ).toggleOnTrue(new LogCommand("operPad", "right stick"));     // (unused) Log the right stick button press
  }

  /****************************************************************************
   * 
   * Initialize default commands for these subsystems
   * Note: Only one default command can be active per subsystem
   */
  private void initDefaultCommands( )
  {

    // Set the default command for the drivetrain to be field-centric driving with joystick input
    m_drivetrain.setDefaultCommand(                                                                   // Drivetrain will execute this command periodically
        m_drivetrain.applyRequest(( ) -> drive                                                        //
            .withVelocityX(kMaxSpeed.times(                                                           // Apply deadband to joystick value
                MathUtil.applyDeadband(-m_driverPad.getLeftY( ), 0.15, 1.0)))  // Drive forward with negative Y (forward)
            .withVelocityY(kMaxSpeed.times(                                                           // Apply deadband to joystick value
                MathUtil.applyDeadband(-m_driverPad.getLeftX( ), 0.15, 1.0)))  // Drive left with negative X (left)
            .withRotationalRate(kMaxAngularRate.times(-m_driverPad.getRightX( )))                     // Drive counterclockwise with negative X (left)
        )                                                                                             //
            .withName("CommandSwerveDrivetrain"));

    // Swerve in idle while the robot is disabled. This ensures the configured neutral mode is applied to the drive motors while disabled.
    RobotModeTriggers.disabled( ).whileTrue(m_drivetrain.applyRequest(( ) -> idle).ignoringDisable(true));

    // Register telemetry logging for the drivetrain
    m_drivetrain.registerTelemetry(logger::telemeterize);
  }

  /****************************************************************************
   * 
   * Checks whether the autonomous delay has changed since the previous poll.
   *
   * @return {@code true} if a new dashboard delay value was observed
   */
  public boolean isAutoDelayChanged( )
  {
    return m_autonomousSelection.autoDelayIsChanged( );
  }

  /****************************************************************************
   * 
   * Returns the selected autonomous command, preloading paths while disabled when called there.
   *
   * @return selected autonomous command or its safe idle fallback
   */
  public Command getAutonomousCommand( )
  {
    return m_autonomousSelection.getAutonomousCommand( );
  }

  /****************************************************************************
   * 
   * Gamepad joystick axis interfaces
   */
  private double getIntakeRotaryAxis( )
  {
    return m_operatorPad.getRightX( );
  }

  /****************************************************************************
   * 
   * Gamepad joystick axis interfaces
   */
  private double getClimberAxis( )
  {
    return -m_operatorPad.getLeftY( );
  }

  /****************************************************************************
   * 
   * Initializes robot subsystems for disabled mode.
   */
  public void disabledInit( )
  {
    m_hid.initialize( );
    m_led.initialize( );
    m_power.initialize( );
    m_vision.initialize( );

    // m_drivetrain.initialize( ); // not needed; drivetrain is initialized in constructor
    m_intake.initialize( );
    m_hopper.initialize( );
    m_kicker.initialize( );
    m_launcher.initialize( );

    m_climber.initialize( );
  }

  /****************************************************************************
   * 
   * Starts commands and configures mechanisms when autonomous mode begins.
   */
  public void autoInit( )
  {
    m_vision.run( );

    m_launcher.initAutonomousRPM( );

    CommandScheduler.getInstance( ).schedule(m_launcher.getLauncherPrimedCommand( ));
    CommandScheduler.getInstance( ).schedule(m_climber.getCalibrateCommand( ));
  }

  /****************************************************************************
   * 
   * Starts commands and configures mechanisms when teleoperated mode begins.
   */
  public void teleopInit( )
  {
    m_vision.run( );

    m_launcher.initTeleopRPM( );
    m_matchShift.teleopInit( );

    CommandScheduler.getInstance( ).schedule(m_launcher.getLauncherPrimedCommand( ));
    CommandScheduler.getInstance( ).schedule(m_climber.getCalibrateCommand( ));
  }

  /****************************************************************************
   * 
   * Runs periodic updates for utility objects that are not command-based subsystems.
   */
  public void robotPeriodic( )
  {
    // Add periodic calls for non-subsystem classes
    m_hid.periodic( );
    m_led.periodic( );
    m_matchShift.periodic( );
  }

}
