package frc.robot.lib.rebuilt;

import com.team254.lib.pathplanner.util.FlippingUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.lib.util.FieldConstants;

/**
 * Simplified field location enum for 2026 Rebuilt game. Replaces the complex
 * ReefBranch/ScoringLocation system from 2025 Reefscape with locations relevant to a shooting game.
 */
public enum FieldLocation {
    // Game piece pickup location (depot)
    DEPOT(
            new Pose2d(
                    new Translation2d(
                            FieldConstants.Depot.depotCenter.getX(),
                            FieldConstants.Depot.depotCenter.getY()),
                    Rotation2d.fromDegrees(180))),

    // Shooting positions - using hub faces
    SHOOTING_NEAR(FieldConstants.Hub.nearFace),
    SHOOTING_FAR(FieldConstants.Hub.farFace),
    SHOOTING_LEFT(FieldConstants.Hub.leftFace),
    SHOOTING_RIGHT(FieldConstants.Hub.rightFace),

    // Climbing - tower approach
    TOWER(new Pose2d(FieldConstants.Tower.centerPoint, Rotation2d.fromDegrees(180))),

    // Outpost
    OUTPOST(new Pose2d(FieldConstants.Outpost.centerPoint, Rotation2d.fromDegrees(0)));

    private final Pose2d bluePose;

    FieldLocation(Pose2d bluePose) {
        this.bluePose = bluePose;
    }

    /**
     * Get the pose for this location, adjusted for alliance color.
     *
     * @param isRedAlliance true if on red alliance
     * @return the pose for this location on the appropriate alliance
     */
    public Pose2d getPose(boolean isRedAlliance) {
        return isRedAlliance ? FlippingUtil.flipFieldPose(bluePose) : bluePose;
    }

    /**
     * Get the blue alliance pose for this location.
     *
     * @return the pose on blue alliance side
     */
    public Pose2d getBluePose() {
        return bluePose;
    }

    /**
     * Check if this is a depot (game piece pickup) location.
     *
     * @return true if this is a depot location
     */
    public boolean isDepot() {
        return this == DEPOT;
    }

    /**
     * Check if this is a shooting location.
     *
     * @return true if this is a shooting location
     */
    public boolean isShootingPosition() {
        return this == SHOOTING_NEAR
                || this == SHOOTING_FAR
                || this == SHOOTING_LEFT
                || this == SHOOTING_RIGHT;
    }

    /**
     * Check if this is the tower (climbing) location.
     *
     * @return true if this is the tower location
     */
    public boolean isTower() {
        return this == TOWER;
    }
}
