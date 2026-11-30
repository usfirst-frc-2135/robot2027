
//
// Vision Class - handle limelight interface
//
package first.robot.lib;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.DataLogManager;

import com.limelightvision.IMUMode;
import com.limelightvision.LEDMode;
import com.limelightvision.Limelight;
import com.limelightvision.PoseEstimateConfig;
import com.limelightvision.PoseEstimateType;
import first.robot.Constants;
import first.robot.Constants.VIConsts;

/****************************************************************************
 * 
 * Vision class
 */
public class Vision
{
  /****************************************************************************
   * Camera-independent target state and horizontal/vertical angles from the front Limelight.
   */
  public record TargetObservation(boolean hasTarget, double txDegrees, double tyDegrees)
  {
  }

  /**
   * Camera-independent pose data for drivetrain estimator fusion.
   *
   * @param pose
   *          estimated field pose
   * @param timestampSeconds
   *          capture timestamp in the estimator's timebase
   * @param standardDeviations
   *          pose-estimate uncertainty supplied by the camera filter
   */
  public record PoseMeasurement(Pose2d pose, double timestampSeconds, Vector<N3> standardDeviations)
  {
  }

  // Constants
  private static final String             kName                = "Vision";  // Name of this subsystem for logging and telemetry
  private static final boolean            kUseMegaTag2         = true;      // Set false to use MegaTag1 pose estimates

  private static final double             untrusted            = PoseEstimateConfig.UNTRUSTED;

  // Objects

  // Start from the default so you do not have to set every value.

  // Megatag 1 (MT1) is the most accurate, but requires a good perspective on the tag. It will reject ambiguous perspectives.
  private static final PoseEstimateConfig mt1Config            = PoseEstimateConfig.defaultMT1( )  //
      .withMinTagCount(1)                                       // At least one tag is required
      .withMaxSingleTagAmbiguity(0.7)                 // MT1 needs low-ambiguity perspectives
      .withMaxSingleTagDistance(3.0)              // Trust a single tag only within 3 m
      .withMaxAvgTagDistance(6.0)                   // With several tags, average distance under 6 m
      .withMinAvgTagArea(0.05)                                // Minimum average tag area           
      .withFieldBounds(16.541, 8.069)   // Reject estimates outside the field
      .withFieldBoundsMargin(0.5)                               // Allow 0.5 m past the field walls
      .withStdDevXY(0.5, 0.05, 2.0)         // 0.5 base, minimum 0.05, maximum 2.0
      .withStdDevTheta(untrusted, untrusted, untrusted)                       // Never fuse vision heading
      .withStdDevDistanceScaling(1.0, 0.0, 6.0) // Linear scaling
      .withStdDevTagCountDivision(0.5);                             // Divide by tag count

  // Megatag 2 (MT2) is less accurate, but can handle ambiguous perspectives. It will accept all perspectives, even if the tag is seen from the back side.
  private static final PoseEstimateConfig mt2Config            = PoseEstimateConfig.defaultMT2( ) //
      .withMinTagCount(1)   //
      .withMaxSingleTagAmbiguity(1.0)                   // MT2 handles ambiguous perspectives, accept all
      .withMaxSingleTagDistance(0.0)                // 0 disables this check
      .withMaxAvgTagDistance(8.0)                     // With several tags, average distance under 8 m            
      .withMinAvgTagArea(0.02)                                  // Minimum average tag area
      .withFieldBounds(16.541, 8.069)     // Reject estimates outside the field
      .withFieldBoundsMargin(0.5)                                 // Allow 0.5 m past the field walls
      .withStdDevXY(0.3, 0.0001, 2.0)         // 0.3 base, minimum 0.0001, maximum 2.0
      .withStdDevTheta(untrusted, untrusted, untrusted)                         // Never fuse vision heading  
      .withStdDevDistanceScaling(0.5, 0.0, 8.0) // Square root of distance for MT2
      .withStdDevTagCountDivision(0.5);                               // Divide by tag count

  private static final Pose3d             kLLFrontInRobotSpace = new Pose3d(-0.024, -0.058, 0.529, new Rotation3d( ));
  private static final Pose3d             kLLBackInRobotSpace  = new Pose3d(-0.298, 0.072, 0.217, new Rotation3d( ));

  // Limelight objects for front and back cameras

  // Front camera configuration (mounted on the front of the robot, facing forward)
  @SuppressWarnings("resource")
  private final Limelight                 m_llFront            = new Limelight(Constants.kLLFrontName, kLLFrontInRobotSpace)  //
      .withPoseEstimateConfig_MT1(mt1Config)    //
      .withPoseEstimateConfig_MT2(mt2Config)    //
      .withTelemetry(true);           // Keep accepted and rejected poses visible on dashboards

  // Back camera configuration (mounted on the back of the robot, facing backward)
  @SuppressWarnings("resource")
  private final Limelight                 m_llBack             = new Limelight(Constants.kLLBackName, kLLBackInRobotSpace)  //
      .withPoseEstimateConfig_MT1(mt1Config)    //
      .withPoseEstimateConfig_MT2(mt2Config)    //
      .withTelemetry(true);           // Keep accepted and rejected poses visible on dashboards   

  // Array of all limelights
  private final List<Limelight>           m_limelights         = List.of(m_llFront, m_llBack);

  /****************************************************************************
   * 
   * Creates and configures the front and rear Limelight cameras.
   */
  public Vision( )
  {
    loadFieldAndDisplayPoses( );       // Identify the field and print useful poses

    initialize( );
  }

  // Put methods for controlling this class here. Call these from Commands.

  /****************************************************************************
   * 
   * Applies the disabled-mode camera settings, including LEDs, processing throttle, priority tag,
   * crop windows, and fiducial offsets.
   */
  public void initialize( )
  {
    DataLogManager.log(String.format("%s: Subsystem initialized!", kName));

    // Legacy cameras with LEDs on front (Limelight 3 and earlier)
    for (Limelight limelight : m_limelights)
    {
      limelight.setLEDMode(LEDMode.FORCE_OFF);
    }

    setCPUThrottleLevel(true);    // Throttle all cameras down when initializing
    // setIMUModeExternalSeed( );           // Set IMU mode to EXTERNAL_SEED mode (load the LL4 internal IMU from robot IMU)

    setPriorityId( );                       // Initialize the priorityid

    // (left, right, top, bottom) crop window limits for target detection (range 0 to 1, where 0 is left or top of image, and 1 is right or bottom of image)
    m_llFront.setCropWindowOverride(-1.0, 1.0, -0.35, 1.0);
    m_llBack.setCropWindowOverride(-1.0, 1.0, -1.0, 1.0);

    m_llFront.setFiducial3DOffsetOverride(new Translation3d(-0.6096, 0.0, 0.0));  // 2 feet behind the tag (in meters) for the front camera
    m_llBack.setFiducial3DOffsetOverride(new Translation3d( ));
  }

  /****************************************************************************
   * 
   * Enables the normal camera processing rate for autonomous or teleoperated operation.
   */
  public void run( )
  {
    DataLogManager.log(String.format("%s: Subsystem running!", kName));

    setCPUThrottleLevel(false);
    // setIMUModeAssistExternal( );
  }

  /****************************************************************************
   * 
   * Print out field layout, tag ID poses, and scoring poses
   */
  private void loadFieldAndDisplayPoses( )
  {
    // Identify the field and load it (any reference loads it)
    DataLogManager.log(String.format("Field: %s width %.2f length %.2f", VIConsts.kGameField, VIConsts.kATField.getFieldWidth( ),
        VIConsts.kATField.getFieldLength( )));

    // DataLogManager.log(String.format("-----"));
    // for (int i = 1; i <= 32; i++)
    // {
    //   DataLogManager.log(String.format("Field: ID %2d %s", i, VIConsts.kATField.getTagPose(i)));
    // }
    // DataLogManager.log(String.format("-----"));
  }

  /***************************************************************************
   * LIMELIGHT HELPERS
   ***************************************************************************/

  /****************************************************************************
   * 
   * Set priorityid and display alliance color
   * 
   * @param throttle
   *          Defaults to 0. Your Limelgiht will process one frame
   *          after skipping <throttle> frames.
   */
  private void setCPUThrottleLevel(boolean throttle)
  {
    DataLogManager.log(String.format("%s: Set Throttle level to %s", kName, throttle));
    m_llFront.setThrottle(throttle ? 100 : 0);
    m_llBack.setThrottle(throttle ? 100 : 0);
  }

  /****************************************************************************
   * 
   * Set IMU mode to passed parameter
   * 
   */
  private void setIMUModes(IMUMode mode)
  {
    DataLogManager.log(String.format("%s: Set IMU Mode to %d (%s)", kName, mode.toString( ), mode));
    m_llFront.setIMUMode(mode);
    m_llBack.setIMUMode(mode);
  }

  /****************************************************************************
   * 
   * Set IMU mode to EXTERNAL_SEED mode (load the LL4 internal IMU from robot IMU)
   * 
   */
  @SuppressWarnings("unused")
  private void setIMUModeExternalSeed( )
  {
    setIMUModes(IMUMode.EXTERNAL);
  }

  /****************************************************************************
   * 
   * Set IMU mode to INTERNAL mode (use the LL4 internal IMU)
   * 
   */
  @SuppressWarnings("unused")
  private void setIMUModeInternal( )
  {
    setIMUModes(IMUMode.INTERNAL);
  }

  /****************************************************************************
   * 
   * Set IMU mode to MT1 ASSIST mode (use the LL4 internal IMU with MT1 updates)
   * 
   */
  @SuppressWarnings("unused")
  private void setIMUModeAssistMT1( )
  {
    setIMUModes(IMUMode.INTERNAL_MT1_ASSIST);
  }

  /****************************************************************************
   * 
   * Set IMU mode to External ASSIST mode (use the LL4 internal IMU with External updates)
   * 
   */
  @SuppressWarnings("unused")
  private void setIMUModeAssistExternal( )
  {
    setIMUModes(IMUMode.INTERNAL_EXTERNAL_ASSIST);
  }

  /****************************************************************************
   * 
   * Set priorityid and display alliance color
   */
  private void setPriorityId( )
  {
    int id = 0;
    String alliance = "Unknown";

    if (MatchState.getAlliance( ).isPresent( ))
    {
      if (MatchState.getAlliance( ).equals(Optional.of(Alliance.RED)))
      {
        alliance = "RED";
        id = 10;
      }
      else if (MatchState.getAlliance( ).equals(Optional.of(Alliance.BLUE)))
      {
        alliance = "BLUE";
        id = 26;
      }

      // Priority ID only used on front camera for auto-aligning to the goal
      m_llFront.setPriorityTagIDOverride(id);
    }

    DataLogManager.log(String.format("%s: Set AprilTag priority id %d (%s)", kName, id, alliance));
  }

  /***************************************************************************
   * AUTO-ALIGN HELPERS
   ***************************************************************************/

  /**
   * Reads accepted pose estimates from all configured cameras for drivetrain fusion.
   * When MegaTag2 is enabled, publishes the supplied robot heading before reading estimates.
   *
   * @param robotHeading
   *          current estimated robot heading, used by MegaTag2
   * @return immutable snapshot of the newly accepted measurements
   */
  public List<PoseMeasurement> readPoseMeasurements(Rotation2d robotHeading)
  {
    PoseEstimateType type = PoseEstimateType.MT1_WPIBLUE;
    if (kUseMegaTag2)
    {
      type = PoseEstimateType.MT2_WPIBLUE;
      Limelight.setSharedRobotOrientation(robotHeading.getDegrees( ));
    }

    List<PoseMeasurement> measurements = new ArrayList<>( );
    for (Limelight camera : m_limelights)
    {
      for (var estimate : camera.readAcceptedPoseEstimates(type))
      {
        measurements.add(new PoseMeasurement(estimate.pose, estimate.timestampSeconds, estimate.stdDevs));
      }
    }

    return List.copyOf(measurements);
  }

  /**
   * Returns a camera-independent snapshot of the front Limelight's target state and angles.
   *
   * @return front-camera target observation; angles are zero when no target is present
   */
  public TargetObservation getFrontTarget( )
  {
    boolean hasTarget = m_llFront.hasTarget( );
    return new TargetObservation(hasTarget, hasTarget ? m_llFront.getTXDegrees( ) : 0.0,
        hasTarget ? m_llFront.getTYDegrees( ) : 0.0);
  }
}
