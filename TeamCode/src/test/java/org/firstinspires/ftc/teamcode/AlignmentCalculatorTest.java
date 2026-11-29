package org.firstinspires.ftc.teamcode;

import org.junit.Test;
import static org.junit.Assert.*;

/**
 * Unit tests for AlignmentCalculator.
 * Tests heading calculations for Pedro Pathing's holdPoint().
 *
 * COORDINATE SYSTEM:
 * - 0 degrees = East (+X direction)
 * - 90 degrees = North (+Y direction)
 * - Positive rotation = counter-clockwise (turn left)
 */
public class AlignmentCalculatorTest {

    private static final double ANGLE_TOLERANCE = 0.01;  // radians (~0.5 degrees)

    // Field positions
    private static final double RED_GOAL_X = 144;
    private static final double RED_GOAL_Y = 144;
    private static final double BLUE_GOAL_X = 0;
    private static final double BLUE_GOAL_Y = 144;

    // ==================== HEADING TO TARGET TESTS ====================

    @Test
    public void testHeadingToTarget_DirectlyEast() {
        double heading = AlignmentCalculator.calculateHeadingToTarget(0, 0, 100, 0);
        assertEquals("East = 0°", 0, heading, ANGLE_TOLERANCE);
    }

    @Test
    public void testHeadingToTarget_DirectlyNorth() {
        double heading = AlignmentCalculator.calculateHeadingToTarget(0, 0, 0, 100);
        assertEquals("North = 90°", Math.PI / 2, heading, ANGLE_TOLERANCE);
    }

    @Test
    public void testHeadingToTarget_DirectlyWest() {
        double heading = AlignmentCalculator.calculateHeadingToTarget(0, 0, -100, 0);
        assertEquals("West = 180°", Math.PI, Math.abs(heading), ANGLE_TOLERANCE);
    }

    @Test
    public void testHeadingToTarget_DirectlySouth() {
        double heading = AlignmentCalculator.calculateHeadingToTarget(0, 0, 0, -100);
        assertEquals("South = -90°", -Math.PI / 2, heading, ANGLE_TOLERANCE);
    }

    @Test
    public void testHeadingToTarget_Northeast() {
        double heading = AlignmentCalculator.calculateHeadingToTarget(0, 0, 100, 100);
        assertEquals("NE = 45°", Math.PI / 4, heading, ANGLE_TOLERANCE);
    }

    @Test
    public void testHeadingToTarget_Northwest() {
        double heading = AlignmentCalculator.calculateHeadingToTarget(0, 0, -100, 100);
        assertEquals("NW = 135°", 3 * Math.PI / 4, heading, ANGLE_TOLERANCE);
    }

    @Test
    public void testHeadingToTarget_RedStartToGoal() {
        // Red start (123, 122) to red goal (144, 144)
        double heading = AlignmentCalculator.calculateHeadingToTarget(123, 122, RED_GOAL_X, RED_GOAL_Y);
        double headingDeg = Math.toDegrees(heading);
        assertTrue("Should be ~46°", headingDeg > 45 && headingDeg < 48);
    }

    @Test
    public void testHeadingToTarget_CenterToRedGoal() {
        double heading = AlignmentCalculator.calculateHeadingToTarget(72, 72, RED_GOAL_X, RED_GOAL_Y);
        assertEquals("Center to red goal = 45°", Math.PI / 4, heading, ANGLE_TOLERANCE);
    }

    @Test
    public void testHeadingToTarget_CenterToBlueGoal() {
        double heading = AlignmentCalculator.calculateHeadingToTarget(72, 72, BLUE_GOAL_X, BLUE_GOAL_Y);
        assertEquals("Center to blue goal = 135°", 3 * Math.PI / 4, heading, ANGLE_TOLERANCE);
    }

    // ==================== NORMALIZE ANGLE TESTS ====================

    @Test
    public void testNormalizeAngle_AlreadyNormalized() {
        assertEquals(0, AlignmentCalculator.normalizeAngle(0), ANGLE_TOLERANCE);
        assertEquals(Math.PI / 2, AlignmentCalculator.normalizeAngle(Math.PI / 2), ANGLE_TOLERANCE);
        assertEquals(-Math.PI / 2, AlignmentCalculator.normalizeAngle(-Math.PI / 2), ANGLE_TOLERANCE);
    }

    @Test
    public void testNormalizeAngle_GreaterThanPi() {
        // 270° should normalize to -90°
        assertEquals(-Math.PI / 2, AlignmentCalculator.normalizeAngle(3 * Math.PI / 2), ANGLE_TOLERANCE);
    }

    @Test
    public void testNormalizeAngle_LessThanNegativePi() {
        // -270° should normalize to 90°
        assertEquals(Math.PI / 2, AlignmentCalculator.normalizeAngle(-3 * Math.PI / 2), ANGLE_TOLERANCE);
    }

    @Test
    public void testNormalizeAngle_FullRotation() {
        assertEquals(0, AlignmentCalculator.normalizeAngle(2 * Math.PI), ANGLE_TOLERANCE);
    }

    // ==================== HEADING ERROR TESTS ====================

    @Test
    public void testHeadingError_NoError() {
        assertEquals(0, AlignmentCalculator.calculateHeadingError(0, 0), ANGLE_TOLERANCE);
    }

    @Test
    public void testHeadingError_TurnLeft() {
        // Current: 0°, Target: 30° → turn left 30°
        double error = AlignmentCalculator.calculateHeadingError(0, Math.toRadians(30));
        assertEquals(Math.toRadians(30), error, ANGLE_TOLERANCE);
    }

    @Test
    public void testHeadingError_TurnRight() {
        // Current: 30°, Target: 0° → turn right 30°
        double error = AlignmentCalculator.calculateHeadingError(Math.toRadians(30), 0);
        assertEquals(Math.toRadians(-30), error, ANGLE_TOLERANCE);
    }

    @Test
    public void testHeadingError_WrapPositive() {
        // Current: 170°, Target: -170° → shortest is +20° (not -340°)
        double error = AlignmentCalculator.calculateHeadingError(
                Math.toRadians(170), Math.toRadians(-170));
        assertEquals(Math.toRadians(20), error, ANGLE_TOLERANCE);
    }

    @Test
    public void testHeadingError_WrapNegative() {
        // Current: -170°, Target: 170° → shortest is -20° (not +340°)
        double error = AlignmentCalculator.calculateHeadingError(
                Math.toRadians(-170), Math.toRadians(170));
        assertEquals(Math.toRadians(-20), error, ANGLE_TOLERANCE);
    }

    // ==================== ALIGNMENT RESULT TESTS ====================

    @Test
    public void testAlignmentResult_CenterField() {
        AlignmentCalculator.AlignmentResult result = AlignmentCalculator.calculateAlignment(
                72, 72, 0, RED_GOAL_X, RED_GOAL_Y);

        assertEquals("Target = 45°", 45, result.getTargetHeadingDegrees(), 0.1);
        assertEquals("Current = 0°", 0, result.getCurrentHeadingDegrees(), 0.1);
        assertEquals("Error = 45°", 45, result.getHeadingErrorDegrees(), 0.1);
    }

    @Test
    public void testAlignmentResult_ToString() {
        AlignmentCalculator.AlignmentResult result = AlignmentCalculator.calculateAlignment(
                72, 72, Math.toRadians(45), RED_GOAL_X, RED_GOAL_Y);

        String str = result.toString();
        assertTrue(str.contains("Target"));
        assertTrue(str.contains("Current"));
        assertTrue(str.contains("Error"));
    }

    // ==================== EDGE CASES ====================

    @Test
    public void testHeadingToTarget_AtGoal() {
        double heading = AlignmentCalculator.calculateHeadingToTarget(
                RED_GOAL_X, RED_GOAL_Y, RED_GOAL_X, RED_GOAL_Y);
        assertEquals("At goal = 0", 0, heading, ANGLE_TOLERANCE);
    }

    @Test
    public void testHeadingToTarget_VeryClose() {
        double heading = AlignmentCalculator.calculateHeadingToTarget(143, 143, RED_GOAL_X, RED_GOAL_Y);
        assertEquals("Very close = 45°", Math.PI / 4, heading, ANGLE_TOLERANCE);
    }
}
