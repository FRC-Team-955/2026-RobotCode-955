package frc.robot.practice;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.SimManager;
import frc.robot.controller.Controller;
import lombok.Getter;
import org.ironmaple.utils.mathutils.GeometryConvertor;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;

public class ObstacleCourseManager {
    @Getter
    private static long lastWaypoint = -1;
    private static ObstacleCourse.Waypoint nextWaypoint = null;
    private static double countdownStartTime = -1;
    private static double runStartTime = -1;

    private static final double distanceForWaypointCompleted = 0.75;
    private static final double distanceForEndCompleted = 0.5;

    @Getter
    private static final double countdownTime = 1.5;

    private static ObstacleCourse.Waypoint getNextWaypoint() {
        ObstacleCourse.Waypoint lowestWaypoint = null;
        for (var waypoint : SimManager.course.waypoints) {
            if (
                    (lowestWaypoint == null || waypoint.index() < lowestWaypoint.index())
                            && waypoint.index() > lastWaypoint
            ) {
                lowestWaypoint = waypoint;
            }
        }
        return lowestWaypoint;
    }

    private static void savePlayTime() {
        if (runStartTime == -1)
            return;

        var runTime = Timer.getFPGATimestamp() - runStartTime;
        try {
            Files.write(Path.of("obstacle_courses", SimManager.course.name + "_play_time.csv"), (runTime + "\n").getBytes(), StandardOpenOption.APPEND, StandardOpenOption.CREATE);
        } catch (IOException ex) {
            throw new RuntimeException(ex);
        }
    }

    private static void reset() {
        savePlayTime();

        // Reset waypoints
        lastWaypoint = -1;
        nextWaypoint = getNextWaypoint();
        ObstacleCoursePublisher.updatePublishedWaypoints();

        // Reset drivebase
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        SimManager.get().driveSimulation.setTransform(GeometryConvertor.toDyn4jTransform(new Pose2d(SimManager.course.start, new Rotation2d())));
        SimManager.get().driveSimulation.setLinearVelocity(0, 0);
        SimManager.get().driveSimulation.setAngularVelocity(0);

        // Start countdown timer
        countdownStartTime = Timer.getFPGATimestamp();
        runStartTime = -1;
    }

    private static void stop(boolean success) {
        // Count time and reset timers
        if (success) {
            var runTime = Timer.getFPGATimestamp() - runStartTime;
            System.out.println("Time: " + runTime);
            try {
                Files.write(Path.of("obstacle_courses", SimManager.course.name + "_run_times.csv"), (runTime + "\n").getBytes(), StandardOpenOption.APPEND, StandardOpenOption.CREATE);
            } catch (IOException ex) {
                throw new RuntimeException(ex);
            }
        }
        savePlayTime();
        countdownStartTime = -1;
        runStartTime = -1;

        // Stop drivebase
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        SimManager.get().driveSimulation.setLinearVelocity(0, 0);
        SimManager.get().driveSimulation.setAngularVelocity(0);
    }

    public static void update() {
        if (Controller.get().a().getAsBoolean() && (countdownStartTime == -1 || runStartTime != -1))
            reset();

        if (runStartTime == -1 && countdownStartTime != -1) {
            double timeElapsed = Timer.getFPGATimestamp() - countdownStartTime;
            if (timeElapsed >= countdownTime) {
                DriverStationSim.setEnabled(true);
                DriverStationSim.notifyNewData();
                runStartTime = Timer.getFPGATimestamp();
                ObstacleCoursePublisher.hideCountdown();
            } else {
                ObstacleCoursePublisher.updateCountdown(timeElapsed);

                // Ensure drivebase stays at start position
                SimManager.get().driveSimulation.setTransform(GeometryConvertor.toDyn4jTransform(new Pose2d(SimManager.course.start, new Rotation2d())));
                SimManager.get().driveSimulation.setLinearVelocity(0, 0);
                SimManager.get().driveSimulation.setAngularVelocity(0);
            }
        } else if (runStartTime != -1) {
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
            if (nextWaypoint != null) {
                if (nextWaypoint.position().getDistance(robot) <= distanceForWaypointCompleted) {
                    lastWaypoint = nextWaypoint.index();
                    nextWaypoint = getNextWaypoint();
                    ObstacleCoursePublisher.updatePublishedWaypoints();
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
