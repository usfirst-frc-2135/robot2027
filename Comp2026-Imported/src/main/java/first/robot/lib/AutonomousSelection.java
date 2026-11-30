package first.robot.lib;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;

import org.json.simple.parser.ParseException;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.SequentialCommandGroup;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.WaitCommand;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.DataLogManager;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;

import bline.field.FlippingUtil;
import bline.path.Path;
import first.robot.Robot;
import first.robot.autos.AutoScore1A;
import first.robot.autos.AutoScore1B;
import first.robot.autos.AutoScore2A;
import first.robot.autos.AutoScore2B;
import first.robot.autos.AutoScore3A;
import first.robot.autos.AutoTest;
import first.robot.commands.LogCommand;
import first.robot.subsystems.Drivetrain;
import first.robot.subsystems.Hopper;
import first.robot.subsystems.Intake;
import first.robot.subsystems.Kicker;
import first.robot.subsystems.Launcher;

/****************************************************************************
 * 
 * Owns dashboard autonomous selection, backend-specific command construction, and initial-pose
 * setup. PathPlanner and BLine autos retain their respective path types and command classes.
 */
public class AutonomousSelection
{
  // Autonomous health/status observability for pit and development debugging
  private static final String kAutoHealthState  = "AutoHealthState";
  private static final String kAutoHealthReason = "AutoHealthReason";
  private static final String kAutoHealthKey    = "AutoHealthAutoKey";
  private static final String kAutoHealthName   = "AutoHealthAutoName";
  private static final String kAutoHealthCmd    = "AutoHealthCommand";
  private static final String kAutoHealthTime   = "AutoHealthTimestamp";

  /** Chooser options for autonomous commands. */
  private enum AutoChooser
  {
    AUTOSTOP,     // Default autonomous command that does not move the robot
    AUTOSCORE1A,  // Autonomous command that scores one game piece and stops
    AUTOSCORE1B,  // Autonomous command that scores one game piece and stops with a different path than AUTOSCORE1A
    AUTOSCORE2A,  // Autonomous command that scores two game pieces and stops
    AUTOSCORE2B,  // Autonomous command that scores two game pieces and stops with a different path than AUTOSCORE2A
    AUTOSCORE3A,  // Autonomous command that scores two game pieces using BLine and stops
    AUTOTEST      // Test autonomous command for debugging
  }

  /** Chooser options for autonomous starting pose. */
  private enum StartPose
  {
    START1,       //  Leftmost starting pose on the field
    START2,       //  Middle starting pose on the field
    START3        //  Rightmost starting pose on the field
  }

  /** Mechanism subsystems passed in for autonomous commands */
  private final Drivetrain                         m_drivetrain;
  private final Intake                             m_intake;
  private final Hopper                             m_hopper;
  private final Kicker                             m_kicker;
  private final Launcher                           m_launcher;
  private final SwerveRequest.Idle                 m_idle          = new SwerveRequest.Idle( );

  private Command                                  m_autoCommand; // The auto command that is currently selected and scheduled for execution
  private List<PathPlannerPath>                    m_ppPathList;  // The list of PathPlanner paths that are loaded for the selected autonomous command

  private final Selectable<AutoChooser>            m_autoChooser   = new Selectable<>( );                               // Dashboard chooser for selecting the autonomous command
  private final Selectable<StartPose>              m_startChooser  = new Selectable<>( );                               // Dashboard chooser for selecting the starting pose
  private double                                   m_autoDelayPrev = 0.0;
  private final TunableDouble                      m_autoDelay     = Tunables.addDouble("AutoDelay", m_autoDelayPrev); // Dashboard tunable for setting the autonomous delay in seconds

  /**
   * Autonomous mode filenames keyed by auto option and starting pose.
   */
  private final HashMap<String, String>            autoPathMap     = new HashMap<>(Map.ofEntries(    //
      Map.entry(AutoChooser.AUTOSTOP.toString( ) + StartPose.START1.toString( ), "Start1_Stop"),
      Map.entry(AutoChooser.AUTOSTOP.toString( ) + StartPose.START2.toString( ), "Start2_Stop"),
      Map.entry(AutoChooser.AUTOSTOP.toString( ) + StartPose.START3.toString( ), "Start3_Stop"),

      Map.entry(AutoChooser.AUTOSCORE1A.toString( ) + StartPose.START1.toString( ), "Start1_NZ1_L1"),
      Map.entry(AutoChooser.AUTOSCORE1A.toString( ) + StartPose.START2.toString( ), "Start2_L2A_L2A"),
      Map.entry(AutoChooser.AUTOSCORE1A.toString( ) + StartPose.START3.toString( ), "Start3_NZ3_L3"),

      Map.entry(AutoChooser.AUTOSCORE1B.toString( ) + StartPose.START1.toString( ), "Start1_NZ1A_NZ1B_NZ1C_L1"),
      Map.entry(AutoChooser.AUTOSCORE1B.toString( ) + StartPose.START2.toString( ), "Start2_L2B_L2B"),
      Map.entry(AutoChooser.AUTOSCORE1B.toString( ) + StartPose.START3.toString( ), "Start3_NZ3A_NZ3B_NZ3C_L3"),

      Map.entry(AutoChooser.AUTOSCORE2A.toString( ) + StartPose.START1.toString( ), "Start1_NZ1_L1_NZ1C_L1"),
      Map.entry(AutoChooser.AUTOSCORE2A.toString( ) + StartPose.START2.toString( ), "Start2_L2B_L2B_L2B"),
      Map.entry(AutoChooser.AUTOSCORE2A.toString( ) + StartPose.START3.toString( ), "Start3_NZ3_L3_NZ3C_L3"),

      Map.entry(AutoChooser.AUTOSCORE2B.toString( ) + StartPose.START1.toString( ), "Start1_NZ1_L1_NZ1_L1"),
      Map.entry(AutoChooser.AUTOSCORE2B.toString( ) + StartPose.START2.toString( ), "Start2_L2A"),
      Map.entry(AutoChooser.AUTOSCORE2B.toString( ) + StartPose.START3.toString( ), "Start3_NZ3_L3_NZ3_L3"),

      Map.entry(AutoChooser.AUTOSCORE3A.toString( ) + StartPose.START1.toString( ), "Start1_S1_L1_L1_L1"),
      Map.entry(AutoChooser.AUTOSCORE3A.toString( ) + StartPose.START2.toString( ), "Start2_S2_L2_L2_L2"),
      Map.entry(AutoChooser.AUTOSCORE3A.toString( ) + StartPose.START3.toString( ), "Start3_S3_L3_L3_L3"),

      Map.entry(AutoChooser.AUTOTEST.toString( ) + StartPose.START1.toString( ), "Start1_T1"),
      Map.entry(AutoChooser.AUTOTEST.toString( ) + StartPose.START2.toString( ), "Start2_T2"),
      Map.entry(AutoChooser.AUTOTEST.toString( ) + StartPose.START3.toString( ), "Start3_T3") //
  ));

  /**
   * BLine - Autonomous filenames keyed by auto option and starting pose.
   */
  private final HashMap<String, ArrayList<String>> bLineAutoMap    = new HashMap<>(Map.ofEntries(    //
      Map.entry(AutoChooser.AUTOSCORE3A.toString( ) + StartPose.START1.toString( ),
          new ArrayList<>(Arrays.asList("S1_L1", "L1_L1"))),
      Map.entry(AutoChooser.AUTOSCORE3A.toString( ) + StartPose.START2.toString( ),
          new ArrayList<>(Arrays.asList("S2_L2", "L2_L2"))),
      Map.entry(AutoChooser.AUTOSCORE3A.toString( ) + StartPose.START3.toString( ),
          new ArrayList<>(Arrays.asList("S3_L3", "L3_L3"))) //
  ));

  /****************************************************************************
   * 
   * Creates the autonomous-selection manager with the robot subsystems required by auto commands.
   *
   * @param drivetrain
   *          drivetrain used by autonomous commands and for initial-pose resets
   * @param intake
   *          intake subsystem used by scoring autos
   * @param hopper
   *          hopper subsystem used by scoring autos
   * @param kicker
   *          kicker subsystem used by scoring autos
   * @param launcher
   *          launcher subsystem used by scoring autos
   */
  public AutonomousSelection(Drivetrain drivetrain, Intake intake, Hopper hopper, Kicker kicker, Launcher launcher)
  {
    m_drivetrain = drivetrain;
    m_intake = intake;
    m_hopper = hopper;
    m_kicker = kicker;
    m_launcher = launcher;
  }

  /****************************************************************************
   * 
   * Publishes the autonomous mode/start choosers, delay control, run button, and health status.
   */
  public void addDashboardWidgets( )
  {
    publishAutoHealthStatus("INIT", "RobotContainerInit", "none", "none", "none");

    m_autoChooser.addDefault("0 - AutoStop", AutoChooser.AUTOSTOP);
    m_autoChooser.add("1 - AutoScore1A", AutoChooser.AUTOSCORE1A);
    m_autoChooser.add("2 - AutoScore1B", AutoChooser.AUTOSCORE1B);
    m_autoChooser.add("3 - AutoScore2A", AutoChooser.AUTOSCORE2A);
    m_autoChooser.add("4 - AutoScore2B", AutoChooser.AUTOSCORE2B);
    m_autoChooser.add("5 - AutoScore3A", AutoChooser.AUTOSCORE3A);
    m_autoChooser.add("9 - AutoTest", AutoChooser.AUTOTEST);
    m_autoChooser.onChange(this::updateAutoChooserCallback);
    Tunables.publish("AutoMode", m_autoChooser);

    m_startChooser.addDefault("START1", StartPose.START1);
    m_startChooser.add("START2", StartPose.START2);
    m_startChooser.add("START3", StartPose.START3);
    m_startChooser.onChange(this::updateStartChooserCallback);
    Tunables.publish("AutoStart", m_startChooser);

    Tunables.addDouble("AutoDelay", 0.0);
    Tunables.publish("AutoChooserRun", new InstantCommand(this::runSelectedAutonomous));
  }

  /****************************************************************************
   * 
   * Requests a rebuild of the selected autonomous command after the dashboard auto option changes.
   *
   * @param option
   *          newly selected autonomous option, or {@code null} if unavailable
   */
  private void updateAutoChooserCallback(AutoChooser option)
  {
    Robot.reloadAutonomousCommand((option != null) ? option.toString( ) : "AutoChooser:null");
  }

  /****************************************************************************
   * 
   * Requests a rebuild of the selected autonomous command after the starting-pose option changes.
   *
   * @param option
   *          newly selected starting pose, or {@code null} if unavailable
   */
  private void updateStartChooserCallback(StartPose option)
  {
    Robot.reloadAutonomousCommand((option != null) ? option.toString( ) : "StartChooser:null");
  }

  /****************************************************************************
   * 
   * Cancels the previously run dashboard auto and schedules a freshly built selected command.
   */
  private void runSelectedAutonomous( )
  {
    if (m_autoCommand != null && m_autoCommand.isScheduled( ))
    {
      m_autoCommand.cancel( );
    }

    m_autoCommand = getAutonomousCommand( );
    CommandScheduler.getInstance( ).schedule(m_autoCommand);
  }

  /****************************************************************************
   * 
   * Reports whether the dashboard autonomous delay has changed since the previous check.
   *
   * @return {@code true} once for each newly observed delay value; otherwise {@code false}
   */
  public boolean autoDelayIsChanged( )
  {
    double autoDelay = m_autoDelay.get( );
    if (m_autoDelayPrev != autoDelay)
    {
      m_autoDelayPrev = autoDelay;
      return true;
    }
    return false;
  }

  /****************************************************************************
   * 
   * Builds a command for the current chooser selection. This may load and parse path files, so the
   * robot calls it while disabled to preload autonomous before entering autonomous mode.
   *
   * @return a valid autonomous command, falling back to an idle command if selection or construction
   *         fails
   */
  public Command getAutonomousCommand( )
  {
    AutoSelectionContext selection = resolveAutoSelectionContext(m_autoChooser, m_startChooser, m_autoDelay.get( ));
    Optional<Alliance> alliance = MatchState.getAlliance( );
    String allianceName = alliance.map(Enum::name).orElse("UNKNOWN");

    DataLogManager.log(String.format("========================================================================"));
    DataLogManager.log(
        String.format("getAuto: alliance: %s  autoKey: %s  autoName: %s", allianceName, selection.autoKey, selection.autoName));
    DataLogManager.log(String.format("========================================================================"));

    String fallbackReason = evaluateAutoMapFallbackReason(selection.autoName);
    if (fallbackReason != null)
    {
      DataLogManager.log(String.format("getAuto: ERROR - no auto mapped for key: %s", selection.autoKey));
      return m_autoCommand = getAutoStopFallback(fallbackReason, selection.autoKey, "missing");
    }

    // Keep backend-specific command construction separated here; the dashboard choice determines
    // whether this selection loads PathPlanner or BLine paths.
    if (selection.autoOption != AutoChooser.AUTOSCORE3A)
    {
      return buildPathPlannerAutoCommand(selection);
    }

    return buildBLineAutoCommand(selection);
  }

  /****************************************************************************
   * 
   * Resolves dashboard chooser values and combines them with the requested delay.
   *
   * @param autoChooser
   *          selected autonomous dashboard chooser
   * @param startChooser
   *          selected starting-pose dashboard chooser
   * @param delay
   *          current autonomous delay in seconds
   * @return resolved auto context; missing chooser values default to stop/start 1
   */
  private AutoSelectionContext resolveAutoSelectionContext(Selectable<AutoChooser> autoChooser,
      Selectable<StartPose> startChooser, double delay)
  {
    AutoChooser autoOption = autoChooser.getSelected( );
    StartPose startOption = startChooser.getSelected( );

    if (autoOption == null)
    {
      autoOption = AutoChooser.AUTOSTOP;
      DataLogManager.log("getAuto: WARNING - AutoMode selection was null, defaulting to AUTOSTOP");
    }
    if (startOption == null)
    {
      startOption = StartPose.START1;
      DataLogManager.log("getAuto: WARNING - AutoStart selection was null, defaulting to START1");
    }

    String autoKey = autoOption.toString( ) + startOption.toString( );
    String autoName = autoPathMap.get(autoKey);
    return new AutoSelectionContext(autoOption, delay, autoKey, autoName);
  }

  /****************************************************************************
   * 
   * Builds a safe idle fallback for an autonomous-selection or construction failure.
   *
   * @param reason
   *          fallback reason token for logs and telemetry
   * @param autoKey
   *          selected auto and starting-pose key
   * @param autoName
   *          resolved auto name, or "missing" when no mapping was available
   * @return idle command named with the supplied fallback reason
   */
  private Command getAutoStopFallback(String reason, String autoKey, String autoName)
  {
    publishAutoHealthStatus("FALLBACK", reason, autoKey, autoName, "AutoStop-" + reason);
    DataLogManager.log(String.format("getAuto: FALLBACK to AutoStop - %s (key=%s name=%s)", reason, autoKey, autoName));
    return m_drivetrain.applyRequest(( ) -> m_idle).withName("AutoStop-" + reason);
  }

  /****************************************************************************
   * 
   * Publishes autonomous readiness or fallback information for pit diagnostics.
   *
   * @param state
   *          health state such as INIT, OK, or FALLBACK
   * @param reason
   *          status or fallback reason; use "Ready" for a successful build
   * @param autoKey
   *          selected auto and starting-pose key
   * @param autoName
   *          resolved auto name
   * @param commandName
   *          selected command name
   */
  private void publishAutoHealthStatus(String state, String reason, String autoKey, String autoName, String commandName)
  {
    Telemetry.log(kAutoHealthState, state);
    Telemetry.log(kAutoHealthReason, reason);
    Telemetry.log(kAutoHealthKey, autoKey);
    Telemetry.log(kAutoHealthName, autoName);
    Telemetry.log(kAutoHealthCmd, commandName);
    Telemetry.log(kAutoHealthTime, org.wpilib.system.Timer.getTimestamp( ));
  }

  /****************************************************************************
   * 
   * Builds an optional pre-run command, falling back to an empty instant command.
   *
   * @param preRunHook
   *          action to execute immediately before the autonomous delay and base command
   * @param requiredSubsystems
   *          subsystems required by the pre-run action
   * @return named instant command containing the supplied hook or a no-op
   */
  private Command buildPreRunCommand(Runnable preRunHook, Subsystem... requiredSubsystems)
  {
    if (requiredSubsystems != null)
    {
      for (Subsystem subsystem : requiredSubsystems)
      {
        Objects.requireNonNull(subsystem, "requiredSubsystem");
      }
    }

    if (preRunHook != null)
    {
      if (requiredSubsystems == null || requiredSubsystems.length == 0)
      {
        return new InstantCommand(preRunHook).withName("AutoPreRunHook");
      }

      return new InstantCommand(preRunHook, requiredSubsystems).withName("AutoPreRunHook");
    }

    return new InstantCommand(( ) ->
    {
      // No pre-run action for this autonomous command.
    }).withName("AutoPreRunHook");
  }

  /****************************************************************************
   * 
   * Wraps a base autonomous command with a pre-run action, diagnostic delay, and the base command.
   *
   * @param preRunHook
   *          action to execute before the delay and base command
   * @param delay
   *          delay in seconds before the base command starts
   * @param baseAutoCommand
   *          validated base autonomous command
   * @param requiredSubsystems
   *          subsystems required by the pre-run action
   * @return wrapped autonomous command; substitutes an idle command if the base is null
   */
  private Command buildFullAutoCommand(Runnable preRunHook, double delay, Command baseAutoCommand,
      Subsystem... requiredSubsystems)
  {
    if (baseAutoCommand == null)
    {
      DataLogManager.log("getAuto: WARNING - baseAutoCommand was null in wrapper; substituting AutoStop");
      baseAutoCommand = m_drivetrain.applyRequest(( ) -> m_idle).withName("AutoStop-WrappedNull");
    }

    return new SequentialCommandGroup(buildPreRunCommand(preRunHook, requiredSubsystems),
        new LogCommand("Autodelay", String.format("Delaying %.1f seconds ...", delay)), new WaitCommand(delay), baseAutoCommand);
  }

  /****************************************************************************
   * 
   * Applies preview odometry and wraps a built command with delayed odometry reset behavior.
   *
   * @param selection
   *          resolved dashboard selection and delay
   * @param baseAutoCommand
   *          backend-specific base autonomous command
   * @param initialPose
   *          alliance-adjusted initial pose, if available
   * @return finalized and, unless stopped, delay-wrapped autonomous command
   */
  private Command finalizeAutoCommand(AutoSelectionContext selection, Command baseAutoCommand, Optional<Pose2d> initialPose)
  {
    m_autoCommand = baseAutoCommand;

    DataLogManager.log(String.format("getAuto: autoMode %s (%s)", selection.autoKey, m_autoCommand.getName( )));
    publishAutoHealthStatus("OK", "Ready", selection.autoKey, selection.autoName, m_autoCommand.getName( ));
    resetOdometryToPose(initialPose);

    if (selection.autoOption != AutoChooser.AUTOSTOP)
    {
      m_autoCommand = buildFullAutoCommand(( ) -> resetOdometryToPose(initialPose), selection.delay, m_autoCommand, m_drivetrain);
    }
    return m_autoCommand;
  }

  /****************************************************************************
   * 
   * Resets drivetrain odometry to the supplied pose when it is valid.
   *
   * @param pose2d
   *          pose to apply, or {@code null}/empty if unavailable
   */
  private void resetOdometryToPose(Optional<Pose2d> pose2d)
  {
    Objects.requireNonNull(pose2d, "pose2d");

    try
    {
      if (pose2d.isEmpty( ))
      {
        DataLogManager.log("getAuto: ERROR! - starting pose is missing");
        return;
      }

      Pose2d pose = pose2d.get( );
      m_drivetrain.resetPose(pose);
      DataLogManager.log(String.format("getAuto: starting pose %s", pose));
    }
    catch (Exception e)
    {
      DataLogManager.log(String.format("getAuto: ERROR! - failed to read/reset starting pose (%s)", e.toString( )));
    }
  }

  /****************************************************************************
   * 
   * Resolved dashboard and delay values used throughout one autonomous build.
   */
  private static final class AutoSelectionContext
  {
    final AutoChooser autoOption;
    final double      delay;
    final String      autoKey;
    final String      autoName;

    /**
     * Creates an immutable snapshot of one resolved autonomous selection.
     *
     * @param autoOption
     *          selected autonomous option
     * @param delay
     *          selected start delay in seconds
     * @param autoKey
     *          concatenated auto/start key used for mappings
     * @param autoName
     *          resolved PathPlanner auto name, or {@code null}
     */
    AutoSelectionContext(AutoChooser autoOption, double delay, String autoKey, String autoName)
    {
      this.autoOption = autoOption;
      this.delay = delay;
      this.autoKey = autoKey;
      this.autoName = autoName;
    }
  }

  /****************************************************************************
   * 
   * Loads and builds the selected PathPlanner-backed autonomous command.
   *
   * @param selection
   *          resolved autonomous mode, starting pose, and delay
   * @return built autonomous command or a safe PathPlanner fallback
   */
  private Command buildPathPlannerAutoCommand(AutoSelectionContext selection)
  {
    try
    {
      m_ppPathList = loadPathListFromAutoFile(selection.autoName);
    }
    catch (ParseException | IOException e)
    {
      DataLogManager.log(String.format("getAuto: ERROR - parse or IO exception when reading the auto file (%s)", e.toString( )));
      return m_autoCommand = getAutoStopFallback("PathPlannerPathLoadError", selection.autoKey, selection.autoName);
    }

    String loadedPathFallbackReason = evaluateLoadedPathFallbackReason(m_ppPathList);
    if (loadedPathFallbackReason != null)
    {
      DataLogManager.log(String.format("getAuto: ERROR - auto path list is empty"));
      return m_autoCommand = getAutoStopFallback(loadedPathFallbackReason, selection.autoKey, selection.autoName);
    }

    DataLogManager.log(String.format("getAuto: %s contains %s paths in list", selection.autoName, m_ppPathList.size( )));

    switch (selection.autoOption)
    {
      default :
      case AUTOSTOP :
        m_autoCommand = m_drivetrain.applyRequest(( ) -> m_idle).withName("AutoStop");
        break;
      case AUTOTEST :
        m_autoCommand = new AutoTest(m_ppPathList, m_drivetrain);
        break;
      case AUTOSCORE1A :
        m_autoCommand = new AutoScore1A(m_ppPathList, m_drivetrain, m_intake, m_hopper, m_kicker, m_launcher);
        break;
      case AUTOSCORE1B :
        m_autoCommand = new AutoScore1B(m_ppPathList, m_drivetrain, m_intake, m_hopper, m_kicker, m_launcher);
        break;
      case AUTOSCORE2A :
        m_autoCommand = new AutoScore2A(m_ppPathList, m_drivetrain, m_intake, m_hopper, m_kicker, m_launcher);
        break;
      case AUTOSCORE2B :
        m_autoCommand = new AutoScore2B(m_ppPathList, m_drivetrain, m_intake, m_hopper, m_kicker, m_launcher);
        break;
    }

    try
    {
      Optional<Pose2d> initialPose = getPathPlannerInitialPose(m_ppPathList);
      return finalizeAutoCommand(selection, m_autoCommand, initialPose);
    }
    catch (RuntimeException e)
    {
      DataLogManager.log(String.format("getAuto: ERROR - PathPlanner build failed (%s)", e.toString( )));
      return m_autoCommand = getAutoStopFallback("PathPlannerBuildError", selection.autoKey, selection.autoName);
    }
  }

  /****************************************************************************
   * 
   * Loads and builds the selected BLine-backed autonomous command.
   *
   * @param selection
   *          resolved autonomous mode, starting pose, and delay
   * @return built BLine autonomous command or a safe BLine fallback
   */
  private Command buildBLineAutoCommand(AutoSelectionContext selection)
  {
    List<String> bLinePathNames = new ArrayList<String>( );
    List<Path> bLinePaths = new ArrayList<Path>( );

    bLinePathNames = bLineAutoMap.get(selection.autoKey);
    if (bLinePathNames == null || bLinePathNames.isEmpty( ))
    {
      DataLogManager.log(String.format("getAuto: ERROR - BLine path name list is empty for key %s", selection.autoKey));
      return m_autoCommand = getAutoStopFallback("BLinePathListEmpty", selection.autoKey, selection.autoName);
    }

    for (String pathName : bLinePathNames)
    {
      try
      {
        Path path = new Path(pathName);
        bLinePaths.add(path);

        List<Path.PathElement> elements = path.getPathElements( );
        for (Path.PathElement element : elements)
        {
          DataLogManager.log(String.format("getAuto: BLine path %s element: %s", pathName, element.toString( )));
        }
      }
      catch (Exception e)
      {
        DataLogManager.log(String.format("getAuto: ERROR - exception when reading the BLine path file (%s)", e.toString( )));
        return m_autoCommand = getAutoStopFallback("BLinePathLoadError", selection.autoKey, selection.autoName);
      }
    }

    if (bLinePaths.isEmpty( ))
    {
      DataLogManager.log(String.format("getAuto: ERROR - no BLine paths were built for key %s", selection.autoKey));
      return m_autoCommand = getAutoStopFallback("BLinePathListEmpty", selection.autoKey, selection.autoName);
    }

    List<Path> finalPaths = new ArrayList<Path>( );

    for (Path path : bLinePaths)
    {
      if (path == null)
      {
        DataLogManager.log(String.format("getAuto: ERROR - BLine path is null for key %s", selection.autoKey));
        return m_autoCommand = getAutoStopFallback("BLinePathNull", selection.autoKey, selection.autoName);
      }

      finalPaths.add(path.setFlipped(MatchState.getAlliance( ).orElse(Alliance.RED) == Alliance.BLUE));
    }

    Path initalPath = finalPaths.get(0);
    initalPath.setFlipped(MatchState.getAlliance( ).orElse(Alliance.RED) == Alliance.BLUE);

    Optional<Pose2d> initialPose = Optional.ofNullable(initalPath.getStartPose( ));
    DataLogManager.log(String.format("getAuto: %s contains %s paths in list", selection.autoName, finalPaths.size( )));

    try
    {
      m_autoCommand = new AutoScore3A(finalPaths, m_drivetrain, m_intake, m_hopper, m_kicker, m_launcher);
      return finalizeAutoCommand(selection, m_autoCommand, initialPose);
    }
    catch (RuntimeException e)
    {
      DataLogManager.log(String.format("getAuto: ERROR - BLine build failed (%s)", e.toString( )));
      return m_autoCommand = getAutoStopFallback(evaluateBLineBuildFallbackReason(e), selection.autoKey, selection.autoName);
    }
  }

  /****************************************************************************
   * 
   * Loads the paths referenced by a PathPlanner auto file.
   *
   * @param autoName
   *          PathPlanner auto-file name, without its file extension
   * @return the ordered paths referenced by the auto
   * @throws ParseException
   *           if the auto file cannot be parsed
   * @throws IOException
   *           if the auto file cannot be read
   */
  public List<PathPlannerPath> loadPathListFromAutoFile(String autoName) throws ParseException, IOException
  {
    return PathPlannerAuto.getPathGroupFromAutoFile(autoName);
  }

  /****************************************************************************
   * 
   * Gets the starting holonomic pose of the first PathPlanner path, flipped for blue alliance in
   * this project configuration.
   *
   * @param pathList
   *          ordered path group; {@code null}, empty, or a null first entry yields an empty result
   * @return the first path's alliance-relative starting pose, if available
   */
  public Optional<Pose2d> getPathPlannerInitialPose(List<PathPlannerPath> pathList)
  {
    if (pathList == null || pathList.isEmpty( ))
    {
      return Optional.empty( );
    }

    PathPlannerPath initialPath = pathList.get(0);
    if (initialPath == null)
    {
      return Optional.empty( );
    }

    Optional<Alliance> alliance = MatchState.getAlliance( );
    boolean flipForBlue = alliance.orElse(Alliance.RED) == Alliance.BLUE;
    Optional<Pose2d> authoredPose = initialPath.getStartingHolonomicPose( );
    if (flipForBlue)
    {
      initialPath = initialPath.flipPath( );
    }
    Optional<Pose2d> selectedPose = initialPath.getStartingHolonomicPose( );

    DataLogManager
        .log(String.format("getAuto: PathPlanner initial pose, alliance = %s flipForBlue = %s authored = %s selected = %s",
            alliance.map(Enum::name).orElse("UNKNOWN"), flipForBlue, authoredPose, selectedPose));
    return selectedPose;
  }

  /****************************************************************************
   * 
   * Checks whether the selected auto key resolved to a PathPlanner auto name.
   *
   * @param autoName
   *          resolved auto name, or {@code null} if the key was not mapped
   * @return {@code null} when mapped; otherwise the fallback-reason token
   */
  public static String evaluateAutoMapFallbackReason(String autoName)
  {
    return autoName == null ? "AutoMapMissing" : null;
  }

  /****************************************************************************
   * 
   * Checks whether a PathPlanner path group was loaded.
   *
   * @param pathList
   *          loaded paths, possibly {@code null}
   * @return {@code null} when non-empty; otherwise the fallback-reason token
   */
  public static String evaluateLoadedPathFallbackReason(List<PathPlannerPath> pathList)
  {
    return pathList == null || pathList.isEmpty( ) ? "PPPathListEmpty" : null;
  }

  /****************************************************************************
   * 
   * Converts a BLine construction failure into its autonomous fallback-reason token.
   *
   * @param error
   *          build failure, or {@code null} if construction succeeded
   * @return {@code null} when there was no failure; otherwise the fallback-reason token
   */
  public static String evaluateBLineBuildFallbackReason(Throwable error)
  {
    return error != null ? "BLineBuildError" : null;
  }
}
