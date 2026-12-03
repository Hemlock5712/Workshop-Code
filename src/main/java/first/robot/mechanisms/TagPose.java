// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;

/**
 * The robot's pose for Align to Tag, measured so that one tag is the source of truth. BLine drives
 * toward a fixed spot, and this tells it how far away the robot is.
 */
public class TagPose {
  private final Vision vision;
  private final CommandSwerveDrivetrain drivetrain;
  private final int tagId;
  private final Pose2d spot;

  // Where odometry says the spot is. Empty until the camera has seen the tag.
  private Pose2d goal = null;

  public TagPose(Vision vision, CommandSwerveDrivetrain drivetrain, int tagId, Pose2d spot) {
    this.vision = vision;
    this.drivetrain = drivetrain;
    this.tagId = tagId;
    this.spot = spot;
  }

  public Pose2d get() {
    Optional<Pose2d> tagSays = vision.whereTagSays(tagId);
    if (tagSays.isPresent()) {
      // How far the tag says we are from the spot, added to where odometry says we are.
      goal = drivetrain.getPose().plus(spot.minus(tagSays.get()));
    }
    if (goal == null) {
      // Never seen: say we are already on the spot, so nothing moves.
      return spot;
    }
    // As far from the spot as odometry says we are from the goal.
    return spot.plus(drivetrain.getPose().minus(goal));
  }
}
