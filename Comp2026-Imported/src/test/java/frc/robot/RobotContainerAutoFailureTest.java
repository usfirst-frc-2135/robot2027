package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;

import java.util.Collections;
import java.util.List;

import org.junit.jupiter.api.Test;

import com.pathplanner.lib.path.PathPlannerPath;

import first.robot.lib.AutonomousSelection;

class RobotContainerAutoFailureTest
{
  @Test
  void evaluateAutoMapFallbackReasonReturnsMissingWhenAutoNameNull( )
  {
    assertEquals("AutoMapMissing", AutonomousSelection.evaluateAutoMapFallbackReason(null));
  }

  @Test
  void evaluateAutoMapFallbackReasonReturnsNullWhenAutoNamePresent( )
  {
    assertNull(AutonomousSelection.evaluateAutoMapFallbackReason("Start1_Stop"));
  }

  @Test
  void evaluateLoadedPathFallbackReasonReturnsEmptyWhenPathListNull( )
  {
    assertEquals("PPPathListEmpty", AutonomousSelection.evaluateLoadedPathFallbackReason(null));
  }

  @Test
  void evaluateLoadedPathFallbackReasonReturnsEmptyWhenPathListEmpty( )
  {
    assertEquals("PPPathListEmpty", AutonomousSelection.evaluateLoadedPathFallbackReason(Collections.emptyList( )));
  }

  @Test
  void evaluateLoadedPathFallbackReasonReturnsNullWhenPathListPresent( )
  {
    @SuppressWarnings("unchecked")
    List<PathPlannerPath> pathList = (List<PathPlannerPath>) (List<?>) List.of(new Object( ));
    assertNull(AutonomousSelection.evaluateLoadedPathFallbackReason(pathList));
  }

  @Test
  void evaluateBLineBuildFallbackReasonReturnsErrorWhenExceptionProvided( )
  {
    assertEquals("BLineBuildError", AutonomousSelection.evaluateBLineBuildFallbackReason(new RuntimeException("boom")));
  }

  @Test
  void evaluateBLineBuildFallbackReasonReturnsNullWhenNoError( )
  {
    assertNull(AutonomousSelection.evaluateBLineBuildFallbackReason(null));
  }
}
