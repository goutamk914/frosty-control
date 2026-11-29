package org.firstinspires.ftc.teamcode.singleshooter;

import com.pedropathing.math.Pose;

/**
 * PoseStorage for Team Absolute Zero - BioBuzz 2026-2027
 *
 * Stores the robot's final pose from autonomous mode so that TeleOp can start
 * from the exact same position, maintaining field-relative control.
 *
 * This is a static singleton pattern - the pose persists between OpMode runs
 * within the same Driver Station session.
 */
public class PoseStorage {
    /**
     * The current robot pose (position and heading on the field).
     * Set by autonomous, read by TeleOp. Null if no auto has run this session.
     */
    public static Pose currentPose = null;
}
