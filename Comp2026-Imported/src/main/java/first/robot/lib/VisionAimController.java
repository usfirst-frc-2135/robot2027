package first.robot.lib;

import org.wpilib.math.filter.MedianFilter;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearVelocity;

/****************************************************************************
 * Calculates proportional chassis velocities from a front-camera target observation.
 */
public class VisionAimController
{
  private static final double kAimingKp    = 0.01;
  private static final double kDrivingKp   = 0.08;
  private static final double kTXOffset    = 0.0;
  private static final double kTYOffset    = 8.0;

  private final MedianFilter  m_filteredTX = new MedianFilter(5);
  private final MedianFilter  m_filteredTY = new MedianFilter(5);

  /**
   * Desired proportional chassis velocities for aiming and ranging.
   *
   * @param angularVelocity
   *          commanded chassis rotation rate
   * @param linearVelocity
   *          commanded forward chassis velocity
   */
  public record Output(AngularVelocity angularVelocity, LinearVelocity linearVelocity)
  {
  }

  /**
   * Calculates target-relative rotation and forward velocity. A missing target contributes zero
   * to each median filter, matching the prior Vision behavior.
   *
   * @param observation
   *          latest front-camera target state and angles
   * @param maxSpeed
   *          speed scale for range control
   * @param maxAngularRate
   *          angular-rate scale for aim control
   * @return filtered proportional chassis velocities
   */
  public Output calculate(Vision.TargetObservation observation, LinearVelocity maxSpeed, AngularVelocity maxAngularRate)
  {
    double sampledTX = observation.hasTarget( ) ? observation.txDegrees( ) + kTXOffset : 0.0;
    double sampledTY = observation.hasTarget( ) ? observation.tyDegrees( ) + kTYOffset : 0.0;

    double proportionalRotation = -m_filteredTX.calculate(sampledTX) * kAimingKp;
    double proportionalRange = -m_filteredTY.calculate(sampledTY) * kDrivingKp;

    return new Output(maxAngularRate.times(proportionalRotation), maxSpeed.times(proportionalRange));
  }
}
