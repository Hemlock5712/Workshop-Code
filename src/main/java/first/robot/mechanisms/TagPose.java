// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import com.limelightvision.FiducialTarget;
import com.limelightvision.Limelight;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform2d;

/**
 * The robot's pose for Align to Tag, measured so that one tag is the source of truth. BLine drives
 * toward a fixed spot, and this tells it how far away the robot is.
 */
public class TagPose {
  private final Limelight camera;
  private final CommandSwerveDrivetrain drivetrain;
  private final int tagId;
  private final Pose2d spot;

  // Where odometry says the spot is. Empty until the camera has seen the tag.
  private Pose2d goal = null;

  public TagPose(String cameraName, CommandSwerveDrivetrain drivetrain, int tagId, Pose2d spot) {
    // A second reader for the same camera. It only peeks at the newest picture, so Vision still
    // gets every frame.
    this.camera = new Limelight(cameraName);
    this.drivetrain = drivetrain;
    this.tagId = tagId;
    this.spot = spot;
  }

  public Pose2d get() {
    Pose2d odometrySays = drivetrain.getPose();
    for (FiducialTarget tag : camera.getLatestResults().fiducialTargets) {
      // Only our tag. Skip it if Limelight could not place it (its pose is all zeros) or saw it at
      // an angle where its answer may be flipped. Above 0.7 ambiguity is not reliable.
      if (tag.fiducialId == tagId && tag.fielded && tag.ambiguity < 0.7) {
        Pose2d tagSays = tag.getRobotPose_FieldSpace().toPose2d();
        // How far the spot is from where the tag says we are.
        Transform2d robotToSpot = spot.minus(tagSays);
        // Go that same distance from where odometry says we are. That is the spot, by odometry.
        goal = odometrySays.plus(robotToSpot);
      }
    }
    if (goal == null) {
      // Never seen: say we are already on the spot, so nothing moves.
      return spot;
    }
    // How far we are from the goal, by odometry.
    Transform2d goalToRobot = odometrySays.minus(goal);
    // Go that same distance from the spot. That is where we are, by the tag.
    return spot.plus(goalToRobot);
  }
}
