package frc.robot.practice;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.SimManager;
import frc.robot.controller.Controller;
import lombok.Getter;
import org.ironmaple.utils.mathutils.GeometryConvertor;

import java.util.Optional;
import java.util.OptionalDouble;
import java.util.OptionalLong;

public class ObstacleCourseManager {
    @Getter
    private static OptionalLong lastWaypoint = OptionalLong.empty();
    private static Optional<ObstacleCourse.Waypoint> nextWaypoint = Optional.empty();
    @Getter
    private static OptionalDouble countdownStartTime = OptionalDouble.empty();
    @Getter
    private static OptionalDouble runStartTime = OptionalDouble.empty();

    private static final double distanceForWaypointCompleted = 0.75;
    private static final double distanceForEndCompleted = 0.5;

    @Getter
    private static final double countdownTime = 1.5;

    private static void updateNextWaypoint() {
        Optional<ObstacleCourse.Waypoint> lowestWaypoint = Optional.empty();
        for (var waypoint : SimManager.course.waypoints) {
            var isBeforeLowest = lowestWaypoint.isEmpty() || waypoint.index() < lowestWaypoint.get().index();

            var isAfterLast = true;
            if (lastWaypoint.isPresent()) {
                isAfterLast = waypoint.index() > lastWaypoint.getAsLong();
            }

            if (isBeforeLowest && isAfterLast) {
                lowestWaypoint = Optional.ofNullable(waypoint);
            }
        }
        nextWaypoint = lowestWaypoint;
    }

    private static void reset() {
        ObstacleCourseTimeTracker.savePlayTime();

        // Reset waypoints
        lastWaypoint = OptionalLong.empty();
        updateNextWaypoint();
        ObstacleCoursePublisher.updateWaypoints();

        // Reset drivebase
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        SimManager.get().driveSimulation.setTransform(GeometryConvertor.toDyn4jTransform(new Pose2d(SimManager.course.start, new Rotation2d())));
        SimManager.get().driveSimulation.setLinearVelocity(0, 0);
        SimManager.get().driveSimulation.setAngularVelocity(0);

        // Start countdown timer
        countdownStartTime = OptionalDouble.of(Timer.getFPGATimestamp());
        runStartTime = OptionalDouble.empty();
    }

    private static void stop(boolean success) {
        // Count time and reset timers
        if (success) {
            ObstacleCourseTimeTracker.saveSuccessfulRunTime();
        }
        ObstacleCourseTimeTracker.savePlayTime();
        countdownStartTime = OptionalDouble.empty();
        runStartTime = OptionalDouble.empty();

        // Stop drivebase
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        SimManager.get().driveSimulation.setLinearVelocity(0, 0);
        SimManager.get().driveSimulation.setAngularVelocity(0);
    }

    public static void update() {
        if (Controller.get().a().getAsBoolean() && (countdownStartTime.isEmpty() || runStartTime.isPresent()))
            reset();

        if (runStartTime.isEmpty() && countdownStartTime.isPresent()) {
            double timeElapsed = Timer.getFPGATimestamp() - countdownStartTime.getAsDouble();
            if (timeElapsed >= countdownTime) {
                DriverStationSim.setEnabled(true);
                DriverStationSim.notifyNewData();
                runStartTime = OptionalDouble.of(Timer.getFPGATimestamp());
                ObstacleCoursePublisher.hideCountdown();
            } else {
                ObstacleCoursePublisher.updateCountdown(timeElapsed);

                // Ensure drivebase stays at start position
                SimManager.get().driveSimulation.setTransform(GeometryConvertor.toDyn4jTransform(new Pose2d(SimManager.course.start, new Rotation2d())));
                SimManager.get().driveSimulation.setLinearVelocity(0, 0);
                SimManager.get().driveSimulation.setAngularVelocity(0);
            }
        } else if (runStartTime.isPresent()) {
            // Check if any modules go out of the field
            for (int i = 0; i < SimManager.get().driveSimulation.getModules().length; i++) {
                var moduleTranslation = GeometryConvertor.toWpilibTranslation2d(SimManager.get().driveSimulation.getWorldPoint(GeometryConvertor.toDyn4jVector2(SimManager.get().driveSimulation.config.moduleTranslations[i])));
                if (
                        moduleTranslation.getX() < 0 ||
                                moduleTranslation.getX() > SimManager.ObstacleCourseArena.fieldSize ||
                                moduleTranslation.getY() < 0 ||
                                moduleTranslation.getY() > SimManager.ObstacleCourseArena.fieldSize
                ) {
                    stop(false);
                }
            }

            var robot = SimManager.get().driveSimulation.getSimulatedDriveTrainPose().getTranslation();
            if (nextWaypoint.isPresent()) {
                if (nextWaypoint.get().position().getDistance(robot) <= distanceForWaypointCompleted) {
                    lastWaypoint = OptionalLong.of(nextWaypoint.get().index());
                    updateNextWaypoint();
                    ObstacleCoursePublisher.updateWaypoints();
                }
            } else {
                // No more waypoints left
                if (SimManager.course.end.getDistance(robot) <= distanceForEndCompleted) {
                    // Done
                    stop(true);
                }
            }
        }
    }
}
