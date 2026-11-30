package first.robot.lib;

import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Supplier;

import org.wpilib.command2.Command;
import org.wpilib.command2.SequentialCommandGroup;
import org.wpilib.command2.Subsystem;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;

import bline.commands.FollowPathV2;
import bline.following.DriveType;
import first.robot.commands.LogCommand;

/****************************************************************************
 * 
 * Owns path-following setup and command construction for the drivetrain.
 */
public final class PathFollower
{
  @FunctionalInterface
  public interface SwerveOutput
  {
    /**
     * Applies robot-relative chassis velocities and PathPlanner's wheel-force feedforwards.
     *
     * @param velocities
     *          requested robot-relative chassis velocity
     * @param wheelForceXNewtons
     *          per-module longitudinal force feedforwards
     * @param wheelForceYNewtons
     *          per-module lateral force feedforwards
     */
    void accept(ChassisVelocities velocities, double[ ] wheelForceXNewtons, double[ ] wheelForceYNewtons);
  }

  private static final PathConstraints      kPPPathConstraints = new PathConstraints( //
      3.5,        // 
      3.5,  // 
      2.0 * Math.PI,             // 
      2.0 * Math.PI              //
  );

  private final Subsystem                   m_drivetrain;             // Subsystem requirement attached to generated commands
  private final Supplier<Pose2d>            m_poseSupplier;           // Supplier of current estimated field pose
  private final Consumer<Pose2d>            m_poseResetter;           // Consumer used to seed/reset the field pose
  private final Supplier<ChassisVelocities> m_velocitySupplier;       // Supplier of current robot-relative chassis velocity
  private final SwerveOutput                m_swerveOutput;           // Applies PathPlanner velocities and force feedforwards
  private final Consumer<ChassisVelocities> m_bLineDriveOutput;       // Retained callback for the disabled BLine integration
  private final BooleanSupplier             m_shouldFlipPath;         // Reports whether PathPlanner should mirror paths for the current alliance

  private RobotConfig                       m_kPPRobotConfig;            // PathPlanner robot configuration
  private boolean                           m_configurationAttempted; // True after the first attempt to load/configure PathPlanner
  private FollowPathV2.Builder              m_bLinePathBuilder;            // Retained BLine path-following builder

  /****************************************************************************
   * 
   * Creates the path follower using drivetrain state and output callbacks.
   *
   * @param drivetrain
   *          subsystem requirement attached to generated commands
   * @param poseSupplier
   *          current estimated field pose
   * @param poseResetter
   *          consumer used to seed/reset the field pose
   * @param velocitySupplier
   *          current robot-relative chassis velocity
   * @param swerveOutput
   *          applies PathPlanner velocities and force feedforwards
   * @param bLineDriveOutput
   *          retained callback for the disabled BLine integration
   * @param shouldFlipPath
   *          reports whether PathPlanner should mirror paths for the current alliance
   */
  public PathFollower(Subsystem drivetrain, Supplier<Pose2d> poseSupplier, Consumer<Pose2d> poseResetter,
      Supplier<ChassisVelocities> velocitySupplier, SwerveOutput swerveOutput, Consumer<ChassisVelocities> bLineDriveOutput,
      BooleanSupplier shouldFlipPath)
  {
    m_drivetrain = Objects.requireNonNull(drivetrain, "driveRequirement");
    m_poseSupplier = Objects.requireNonNull(poseSupplier, "poseSupplier");
    m_poseResetter = Objects.requireNonNull(poseResetter, "poseResetter");
    m_velocitySupplier = Objects.requireNonNull(velocitySupplier, "velocitySupplier");
    m_swerveOutput = Objects.requireNonNull(swerveOutput, "swerveOutput");
    m_bLineDriveOutput = Objects.requireNonNull(bLineDriveOutput, "bLineDriveOutput");
    m_shouldFlipPath = Objects.requireNonNull(shouldFlipPath, "shouldFlipPath");
  }

  /****************************************************************************
   * 
   * Configures PathPlanner's global AutoBuilder once and returns the loaded robot configuration.
   *
   * @return robot configuration when loading/configuration succeeds; otherwise empty
   */
  public Optional<RobotConfig> configureFollowers( )
  {
    if (m_configurationAttempted)
    {
      return Optional.ofNullable(m_kPPRobotConfig);
    }
    m_configurationAttempted = true;

    try
    {
      RobotConfig config = RobotConfig.fromGUISettings( );
      AutoBuilder.configure(    //
          m_poseSupplier,       // Supplier of current robot pose
          m_poseResetter,       // Consumer used to seed/reset the field pose 
          m_velocitySupplier,   //  Supplier of current robot-relative chassis velocity
          // (velocities) -> driveRobotRelative(velocities),    // FUTURE: swerve setpoint generator sample code (supposed to be more accurate)
          (velocities, feedforwards) -> m_swerveOutput.accept(  //
              velocities,                                       //  requested robot-relative chassis velocity
              feedforwards.robotRelativeForcesXNewtons( ),  //  per-module longitudinal force feedforwards
              feedforwards.robotRelativeForcesYNewtons( )), //  per-module lateral force feedforwards  
          new PPHolonomicDriveController(             // PID controllers for translation and rotation
              new PIDConstants(10, 0, 0),   //  translation PID constants
              new PIDConstants(7, 0, 0)),   //  rotation PID constants
          config,                                     // Robot configuration from PathPlanner GUI settings
          m_shouldFlipPath,                           // Informs PathPlanner to mirror paths for the current alliance
          m_drivetrain                                // Subsystem requirement attached to generated commands
      );

      m_kPPRobotConfig = config;
    }
    catch (Exception ex)
    {
      DriverStationErrors.reportError("Failed to load PathPlanner config and configure AutoBuilder", ex.getStackTrace( ));
    }

    /**
     * BLine PathBuilder - retained as the alternate path-following library.
     */
    m_bLinePathBuilder = new FollowPathV2.Builder(             // Create a new FollowPathV2.Builder
        DriveType.SWERVE,                             //
        m_drivetrain,                                 // Drive subsystem for path following
        m_poseSupplier,                               // Supplier of current robot pose
        m_poseResetter,                               // Consumer to reset the robot pose
        m_velocitySupplier,                           // Supplier of current robot velocities
        m_bLineDriveOutput,                           // Consumer of ChassisVelocities to drive the robot
        new PIDController(2.0, 0.0, 0.0),    // PID constants for translation
        new PIDController(2.0, 0.0, 0.0),    // PID constants for rotation
        new PIDController(0.2, 0.0, 0.0)     // PID constants for steering
    )                                                 //
        .withShouldFlip(( ) ->
        {
          return MatchState.getAlliance( ).orElse(Alliance.RED) == Alliance.BLUE;
        });                    // Use default behavior for flipping paths based on alliance color
    // .withTRatioBasedTranslationHandoffs(true);  // TODO: (not in 2027?) Use T-ratio based translation handoffs

    return Optional.ofNullable(m_kPPRobotConfig);
  }

  /****************************************************************************
   * 
   * Creates a command to follow a previously loaded PathPlanner path.
   *
   * @param path
   *          path to follow
   * @return named PathPlanner follow command
   */
  public Command getPPFollowPath(PathPlannerPath path)
  {
    return AutoBuilder.followPath(path) //
        .withName("PPFollowPath");
  }

  /****************************************************************************
   * 
   * Creates and follows a non-flipping PathPlanner path between two poses.
   *
   * @param startPose
   *          current field pose
   * @param goalPose
   *          desired field pose and terminal heading
   * @return command that logs and follows the generated path
   */
  public Command getPPFollowPathToPoseCommand(Pose2d startPose, Pose2d goalPose)
  {
    List<Waypoint> waypoints = PathPlannerPath.waypointsFromPoses(startPose, goalPose);
    PathPlannerPath path =
        new PathPlannerPath(waypoints, kPPPathConstraints, null, new GoalEndState(0.0, goalPose.getRotation( )));
    path.preventFlipping = true;

    return new SequentialCommandGroup(
        new LogCommand("FollowPathToPose", String.format("current %s goal %s", startPose, goalPose)),
        AutoBuilder.followPath(path)) //
            .withName("PPFollowPathToPose");
  }

  /****************************************************************************
   * 
   * Creates a PathPlanner pathfinding command to the requested pose.
   * NOTE: Pathfinding is when pathplanner attempts to avoid field obstacles and generate a path to
   * the goal pose. This is different from simply following a path between two poses.
   *
   * @param currentPose
   *          current pose included in the alignment log
   * @param goalPose
   *          destination pose
   * @return command that logs and pathfinds to the destination
   */
  public Command getPPPathfindToPoseCommand(Pose2d currentPose, Pose2d goalPose)
  {
    return new SequentialCommandGroup(
        new LogCommand("PathfindToPose", String.format("current %s goal %s", currentPose, goalPose)),
        AutoBuilder.pathfindToPose(goalPose, kPPPathConstraints, 0.0)) //
            .withName("PPPathfindToPose");
  }

  /****************************************************************************
   * 
   * @return the retained BLine builder, or {@code null} until BLine setup is enabled
   */
  public FollowPathV2.Builder getBLinePathBuilder( )
  {
    return m_bLinePathBuilder;
  }
}
