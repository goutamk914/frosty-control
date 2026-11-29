package org.firstinspires.ftc.teamcode;

import org.junit.Test;

/**
 * Generates results tables for alignment calculations.
 * Run: ./gradlew :TeamCode:testDebugUnitTest
 */
public class AlignmentCalculatorTableTest {

    private static final double RED_GOAL_X = 144;
    private static final double RED_GOAL_Y = 144;
    private static final double BLUE_GOAL_X = 0;
    private static final double BLUE_GOAL_Y = 144;

    @Test
    public void printAlignmentResultsTable() {
        System.out.println("\n" + "=".repeat(90));
        System.out.println("ALIGNMENT CALCULATOR - Target Headings for Pedro Pathing holdPoint()");
        System.out.println("=".repeat(90));

        System.out.printf("%-25s | %-10s | %-10s | %-12s | %-12s | %-12s%n",
                "Test Case", "Robot X", "Robot Y", "Robot Hdg", "Target Hdg", "Error");
        System.out.println("-".repeat(90));

        printSection("RED ALLIANCE (Goal: 144, 144)");
        printResult("Red Start (aligned)", 123, 122, 46, RED_GOAL_X, RED_GOAL_Y);
        printResult("Red Start (facing N)", 123, 122, 90, RED_GOAL_X, RED_GOAL_Y);
        printResult("Red Start (facing E)", 123, 122, 0, RED_GOAL_X, RED_GOAL_Y);

        printSection("CENTER FIELD (72, 72)");
        printResult("Center (facing goal)", 72, 72, 45, RED_GOAL_X, RED_GOAL_Y);
        printResult("Center (facing N)", 72, 72, 90, RED_GOAL_X, RED_GOAL_Y);
        printResult("Center (facing E)", 72, 72, 0, RED_GOAL_X, RED_GOAL_Y);
        printResult("Center (opposite)", 72, 72, -135, RED_GOAL_X, RED_GOAL_Y);

        printSection("BLUE ALLIANCE (Goal: 0, 144)");
        printResult("Blue start", 20, 122, 135, BLUE_GOAL_X, BLUE_GOAL_Y);
        printResult("Blue center", 72, 72, 135, BLUE_GOAL_X, BLUE_GOAL_Y);

        System.out.println("=".repeat(90));
        System.out.println("\nLEGEND:");
        System.out.println("  Target Hdg: Pass to follower.holdPoint(new Pose(x, y, targetHeading))");
        System.out.println("  Error: How much robot needs to rotate (+ = left, - = right)");
    }

    private void printSection(String title) {
        System.out.println();
        System.out.printf(">>> %s%n", title);
        System.out.println("-".repeat(90));
    }

    private void printResult(String name, double robotX, double robotY, double robotHeadingDeg,
                             double goalX, double goalY) {
        AlignmentCalculator.AlignmentResult result = AlignmentCalculator.calculateAlignment(
                robotX, robotY, Math.toRadians(robotHeadingDeg), goalX, goalY);

        System.out.printf("%-25s | %10.1f | %10.1f | %11.1f° | %11.1f° | %11.1f°%n",
                name, robotX, robotY, robotHeadingDeg,
                result.getTargetHeadingDegrees(), result.getHeadingErrorDegrees());
    }

    @Test
    public void printHeadingToTargetTable() {
        System.out.println("\n" + "=".repeat(70));
        System.out.println("HEADING TO TARGET - Basic Directions");
        System.out.println("=".repeat(70));

        System.out.printf("%-15s | %-10s | %-10s | %-10s | %-10s | %-10s%n",
                "Direction", "From X", "From Y", "To X", "To Y", "Heading");
        System.out.println("-".repeat(70));

        printHeading("East", 0, 0, 100, 0);
        printHeading("North", 0, 0, 0, 100);
        printHeading("West", 0, 0, -100, 0);
        printHeading("South", 0, 0, 0, -100);
        printHeading("NE (45°)", 0, 0, 100, 100);
        printHeading("NW (135°)", 0, 0, -100, 100);

        System.out.println("=".repeat(70));
    }

    private void printHeading(String name, double fromX, double fromY, double toX, double toY) {
        double heading = AlignmentCalculator.calculateHeadingToTarget(fromX, fromY, toX, toY);
        System.out.printf("%-15s | %10.0f | %10.0f | %10.0f | %10.0f | %10.1f°%n",
                name, fromX, fromY, toX, toY, Math.toDegrees(heading));
    }
}
