//
// Swerve Subystem - command-based swerve subsystem
//
package first.robot.subsystems;

import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;

import java.util.Objects;
import java.util.Optional;

import org.wpilib.command2.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.Units;
import org.wpilib.networktables.BooleanEntry;
import org.wpilib.networktables.DoubleArrayEntry;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructSubscriber;
import org.wpilib.system.DataLogManager;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearVelocity;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FlippingUtil;

import bline.commands.FollowPathV2;
import first.robot.Constants;
import first.robot.Constants.VIConsts;
import first.robot.generated.CommandSwerveDrivetrain;
import first.robot.generated.TunerConstants;
import first.robot.lib.PathFollower;
import first.robot.lib.Vision;
import first.robot.lib.phoenix.PhoenixUtil;

/****************************************************************************
 * 
 * Class that extends the TunerX generated CommandSwerveDrivetrain class and extends it with
 * additional functionality for the robot.
 */
public class Drivetrain extends CommandSwerveDrivetrain
{
  /***********************************************************************************/
  /***********************************************************************************/

  /** Swerve request to apply during robot-centric path following */
  private final SwerveRequest.ApplyRobotVelocity m_pathApplyRobotVelocity = new SwerveRequest.ApplyRobotVelocity( );

  /* Get the network tables instance */
  private final NetworkTableInstance             inst                     = NetworkTableInstance.getDefault( );
  private final NetworkTable                     kSwerveTable             = inst.getTable("swerve");

  /* Limelight enable control as network table entry */
  private final BooleanEntry                     m_useLimelightEntry      =
      kSwerveTable.getBooleanTopic("useLimelight").getEntry(true);  // Default to true so Limelight is used for vision updates

  /* Swerve auto-align to a pose constants */
  private static final double                    kOptimalDistance         = Units.inchesToMeters(141.0);
  private static final double                    kAimingKp                = 0.012;
  private static final double                    kDrivingKp               = 0.6;

  /* Robot set pose entry and auto-align controls */
  private final DoubleArrayEntry                 m_setPoseEntry           =
      kSwerveTable.getDoubleArrayTopic("setPose").getEntry(new double[3]);
  private DoublePublisher                        m_rangePub               = kSwerveTable.getDoubleTopic("AlignRange").publish( );
  private DoublePublisher                        m_aimPub                 = kSwerveTable.getDoubleTopic("AlignAim").publish( );

  /* Pose entry from SwerveTelemetry used for auto-align to a pose */
  private final NetworkTable                     kDriveStateTable         = inst.getTable("DriveState");
  private final StructSubscriber<Pose2d>         m_driveStatePose         =
      kDriveStateTable.getStructTopic("Pose", Pose2d.struct).subscribe(new Pose2d( ));

  private final Vision                           m_vision;
  private final PathFollower                     m_pathFollower;

  /* Swerve module distances for swerve kinematics calibration */
  private double[ ]                              m_moduleDistances        = new double[4];

  /* Swerve setpoint generator variables */
  // private SwerveSetpointGenerator                m_setpointGenerator;
  // private SwerveSetpoint                         m_previousSetpoint;

  /* Hub center for auto-align */
  private Translation2d                          m_hubCenter              = new Translation2d( );

  /****************************************************************************
   * 
   * Drivetrain constructor
   * 
   * Constructs the drivetrain, initializes hardware/device connectivity, configures PathPlanner,
   * and publishes drivetrain dashboard controls.
   *
   * @param vision
   *          camera service used to retrieve pose measurements for odometry fusion
   */
  public Drivetrain(Vision vision)
  {
    super(TunerConstants.DrivetrainConstants, TunerConstants.FrontLeft, TunerConstants.FrontRight, TunerConstants.BackLeft,
        TunerConstants.BackRight);

    m_vision = Objects.requireNonNull(vision, "vision");
    m_pathFollower = new PathFollower(    //
        this,                             //  drivetrain subsystem requirement
        ( ) -> getState( ).Pose,          //  current estimated field pose
        this::resetPose,                  //  reset pose function
        ( ) -> getState( ).Velocity,      //  current velocity
        this::applySwerveOutput,     //  apply path planner output function
        this::driveRobotRelative,         //  drive robot relative function
        ( ) -> MatchState.getAlliance( ).orElse(Alliance.RED) == Alliance.BLUE //  blue alliance condition
    );

    checkSwerveDevices( );

    configurePathFollowers( );
    initDashboard( );
  }

  /****************************************************************************
   * 
   * Updates the base drivetrain and fuses eligible vision measurements into its pose estimator.
   * Vision measurements are ignored while robot angular velocity exceeds the configured safety limit.
   */
  @Override
  public void periodic( )
  {
    super.periodic( );

    // Fuse camera-independent vision measurements when enabled and robot rotation is slow enough.
    if (m_useLimelightEntry.get( ) && Math.abs(getPigeon2( ).getAngularVelocityZWorld( ).getValue( ).in(DegreesPerSecond)) < 360)
    {
      for (Vision.PoseMeasurement measurement : m_vision.readPoseMeasurements(getState( ).Pose.getRotation( )))
      {
        super.addVisionMeasurement(measurement.pose( ), measurement.timestampSeconds( ), measurement.standardDeviations( ));
      }
    }
  }

  /****************************************************************************
   * 
   * Check all swerve devices for proper connectivity and report any errors to the driver station.
   */
  private void checkSwerveDevices( )
  {
    SwerveModule<?, ?, ?>[ ] modules = this.getModules( );
    for (SwerveModule<?, ?, ?> module : modules)
    {
      PhoenixUtil.getInstance( ).talonFXInitialize((TalonFX) module.getDriveMotor( ), "Drive Motor", null);
      PhoenixUtil.getInstance( ).talonFXInitialize((TalonFX) module.getSteerMotor( ), "Steer Motor", null);
      PhoenixUtil.getInstance( ).canCoderInitialize((CANcoder) module.getEncoder( ), "Encoder", null);
    }
    PhoenixUtil.getInstance( ).pigeon2Initialize(this.getPigeon2( ), null);
  }

  /****************************************************************************
   * 
   * Configure the active PathPlanner follower and initializes the retained swerve setpoint generator.
   * The setpoint generator remains available for future compatibility, but is not the active
   * AutoBuilder output.
   */
  private void configurePathFollowers( )
  {
    m_pathFollower.configureFollowers( ).ifPresent(config ->
    {
      //
      // TODO: SwerveSetpointGenerator
      //
      // FUTURE:  Setpoint generator defined and untested for path following, but not used in the AutoBuilder above.
      // m_setpointGenerator = new SwerveSetpointGenerator(  //
      //     config,                                         // The robot configuration used for generating trajectories and running path following.
      //     Units.rotationsToRadians(10.0)        // The max rotation velocity of a swerve module in rads/s. Should be stored in your Constants file
      // );

      //
      // Initialize the previous setpoint to the robot's current velocities and module states
      // ChassisVelocities currentSpeeds = this.getState( ).Velocity;           // Method to get current robot-relative chassis velocities
      // SwerveModuleState[ ] currentStates = this.getState( ).ModuleStates;    // Method to get the current swerve module states
      // m_previousSetpoint = new SwerveSetpoint(currentSpeeds, currentStates, DriveFeedforwards.zeros(config.numModules));
    });
  }

  /****************************************************************************
   * 
   * Add dashboard widgets and network table entries
   */
  private void initDashboard( )
  {
    m_setPoseEntry.set(new double[3]);

    // Adds a button for resetting the robot pose to the current pose of the drivetrain. This is useful for testing and debugging.
    Tunables.publish("SetPose", getResetPoseCommand( ));
  }

  /****************************************************************************
   * 
   * Generates and applies a discretized swerve setpoint from a robot-relative chassis velocity.
   *
   * @param velocities
   *          desired robot-relative chassis velocity
   */
  public void driveRobotRelative(ChassisVelocities velocities)
  {
    // TODO: SwerveSetpointGenerator
    // Note: it is important to not discretize velocities before or after
    // using the setpoint generator, as it will discretize them for you
    // m_previousSetpoint = m_setpointGenerator.generateSetpoint(  //
    //     m_previousSetpoint,       // The previous setpoint
    //     velocities,                   // The desired target velocities
    //     0.02                    // The loop time of the robot code, in seconds
    // );

    // setControl(new SwerveRequest.ApplyRobotVelocity( ).withVelocity(m_previousSetpoint.robotRelativeSpeeds( )));
    // setModuleStates(m_previousSetpoint.moduleStates( )); // FUTURE: swerve setpoint generator sample code
  }

  /****************************************************************************
   *
   * Applies a PathPlanner-derived robot-relative velocity and per-module force feedforwards to the
   * drivetrain's swerve control request.
   *
   * @param velocities
   *          robot-relative chassis velocity requested by PathPlanner
   * @param wheelForceXNewtons
   *          longitudinal force feedforward for each swerve module
   * @param wheelForceYNewtons
   *          lateral force feedforward for each swerve module
   */
  private void applySwerveOutput(ChassisVelocities velocities, double[ ] wheelForceXNewtons, double[ ] wheelForceYNewtons)
  {
    setControl(m_pathApplyRobotVelocity                     //
        .withVelocity(velocities.discretize(0.020))         // 20ms discretization for path following
        .withWheelForceFeedforwardsX(wheelForceXNewtons)    // per-module longitudinal force feedforwards
        .withWheelForceFeedforwardsY(wheelForceYNewtons));  // per-module lateral force feedforwards
  }

  /****************************************************************************
   * 
   * @return the retained BLine builder, or {@code null} until BLine setup is enabled
   */
  public FollowPathV2.Builder getBLinePathBuilder( )
  {
    return m_pathFollower.getBLinePathBuilder( );
  }

  /***************************************************************************
   * COMMAND FACTORIES
   ***************************************************************************/

  /****************************************************************************
   *
   * Reset robot pose command factory.
   * This command will reset the robot pose to the pose in the network table entry "setPose".
   * 
   * @return Command to reset robot pose
   */
  private Command getResetPoseCommand( )
  {
    return this.runOnce(( ) -> resetPose(new Pose2d(new Translation2d(m_setPoseEntry.get( )[0], //
        m_setPoseEntry.get( )[1]),                  //
        new Rotation2d(m_setPoseEntry.get( )[2])))  //
    )                                               //
        .withName("ResetOdometry").ignoringDisable(true);
  }

  /****************************************************************************
   *
   * Log current module positions and calculate an average distance if requested
   * 
   * @param end
   *          If true, calculate the average distance traveled by the modules since the last call to
   * @return Command to log module positions and calculate average distance
   */
  public Command getModulePositionsCommand(boolean end)
  {
    return this.runOnce(( ) ->
    {
      if (!end)
      {
        for (int i = 0; i < 4; i++)
        {
          m_moduleDistances[i] = this.getState( ).ModulePositions[i].distance;
        }
      }
      else
      {
        double average = 0;
        for (int i = 0; i < 4; i++)
        {
          m_moduleDistances[i] = this.getState( ).ModulePositions[i].distance - m_moduleDistances[i];
          average += Math.abs(m_moduleDistances[i]);
        }
        average /= 4;
        DataLogManager.log(String.format("%s:  0: %.3f 1: %.3f 2: %.3f 3: %.3f average %.3f", this.getName( ),
            m_moduleDistances[0], m_moduleDistances[1], m_moduleDistances[2], m_moduleDistances[3], average));
      }
    }).ignoringDisable(true);
  }

  /****************************************************************************
   *
   * Pathplanner path following command factory.
   * Construct a PathPlanner path following command used in autonomous
   * 
   * @param ppPath
   *          PathPlannerPath to follow
   * @return Command to follow the specified PathPlannerPath
   */
  public Command getPPPathCommand(PathPlannerPath ppPath)
  {
    // Create a path following command using AutoBuilder. This will also trigger event markers.
    return m_pathFollower.getPPFollowPath(ppPath);
  }

  /****************************************************************************
   *
   * Calculates the alliance-adjusted field goal pose opposite AprilTag 16.
   *
   * @param currentPose
   *          reserved for future game-specific target selection based on robot location
   * @return alliance-adjusted target pose
   */
  private static Pose2d findGoalPose(Pose2d currentPose)
  {
    Pose2d tagPose = VIConsts.kATField.getTagPose(16).get( ).toPose2d( );
    Pose2d goalPose = tagPose.transformBy(new Transform2d(0, 0, Rotation2d.k180deg));

    if (MatchState.getAlliance( ).orElse(Alliance.RED) == Alliance.BLUE)
    {
      goalPose = FlippingUtil.flipFieldPose(goalPose);
    }

    DataLogManager.log(String.format("Vision: goal pose %s", goalPose));
    return goalPose;
  }

  /****************************************************************************
   *
   * Pathplanner path following command factory.
   * Creates a PathPlanner command that follows a generated path from the current pose to the goal
   * pose.
   *
   * @return command that follows the generated PathPlanner pose-to-pose path
   */
  public Command getPPFollowPathToGoalCommand( )
  {
    Pose2d currentPose = m_driveStatePose.get( );         // Get the current robot pose from odometry
    Pose2d goalPose = findGoalPose(currentPose);   // Find the goal pose using the nearest AprilTag

    return m_pathFollower.getPPFollowPathToPoseCommand(currentPose, goalPose);
  }

  /****************************************************************************
   *
   * Pathplanner path finding command factory.
   * Creates a PathPlanner pathfinding command from the current pose to the alliance-adjusted goal
   * pose.
   *
   * @return command that uses PathPlanner pathfinding to reach the goal pose
   */
  public Command getPPPathfindToGoalCommand( )
  {
    Pose2d currentPose = m_driveStatePose.get( );       // Get the current robot pose from odometry
    Pose2d goalPose = findGoalPose(currentPose); // Find the goal pose using the nearest AprilTag

    return m_pathFollower.getPPPathfindToPoseCommand(currentPose, goalPose);
  }

  /****************************************************************************
   * 
   * Auto-aiming control using current robot pose from odometry
   * 
   * @param diffAngle
   *          difference between robot rotation and rotation to hub
   * @param maxAngularRate
   *          max angular rate to scale against
   * @return desired proportional angular velocity to rotate the chassis
   */
  public AngularVelocity aimProportional(double diffAngle, AngularVelocity maxAngularRate)
  {
    double proportionalFactor = diffAngle * kAimingKp;

    return maxAngularRate.times(proportionalFactor);
  }

  /****************************************************************************
   * 
   * Auto-aiming control using current robot pose from odometry
   * 
   * @param distanceToHub
   *          distance to the hub in meters
   * @param maxSpeed
   *          max speed to scale against
   * @return desired proportional linear velocity in chassis forward direction
   */
  public LinearVelocity rangeProportional(double distanceToHub, LinearVelocity maxSpeed)
  {
    double proportionalFactor = -(kOptimalDistance - distanceToHub) * kDrivingKp;

    return maxSpeed.times(proportionalFactor);
  }

  /****************************************************************************
   * 
   * Command factory for auto-aligning to the hub using Limelight vision and odometry.
   * This command will calculate the difference in angle and distance to the hub, and then apply a
   * proportional control to drive the robot towards the hub while aligning its rotation.
   * Only aligns the front Limelight.
   * 
   * @return auto-align to hub command
   */
  public Command getAutoAlignToHubCommand( )
  {
    // Return a command that applies a swerve request based on the current robot pose and the hub position
    return this.applyRequest(( ) ->
    {
      // Sets hub center depending on whether alliance is red, blue, or missing
      Optional<Alliance> alliance = MatchState.getAlliance( );
      m_hubCenter = (alliance.equals(Optional.of(Alliance.RED))) ? Constants.kHubCenterRed : Constants.kHubCenterBlue;

      Pose2d robotPose = m_driveStatePose.get( );

      // Subtracts current robot pose from hub pose
      Translation2d translation = m_hubCenter.minus(robotPose.getTranslation( ));

      Optional<Rotation2d> hubRotation = translation.getAngle( );

      // Gets difference in current robot rotation and that of the hub
      double diffAngle = (hubRotation.isPresent( )) ? hubRotation.get( ).minus(robotPose.getRotation( )).getDegrees( ) : 0.0;

      // Gets distance from current robot position and that of the hub
      double distanceToHub = m_hubCenter.getDistance(robotPose.getTranslation( ));

      m_aimPub.set(diffAngle);
      m_rangePub.set(distanceToHub);

      // Return a new SwerveRequest that applies the calculated velocities and rotational rate to the robot
      return new SwerveRequest.RobotCentric( )
          .withVelocityX(this.rangeProportional(distanceToHub, TunerConstants.kSpeedAt12Volts))       //
          .withVelocityY(0)                                                                  //
          .withRotationalRate(this.aimProportional(diffAngle, RotationsPerSecond.of(1.0))     //
      );
    }) //
        .withName("AutoAlignToHub");
  }
}
