package frc.robot.practice;

import edu.wpi.first.wpilibj.Timer;
import frc.robot.SimManager;
import lombok.Getter;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;

public class ObstacleCourseTimeTracker {
    private static double totalPlayTimeSeconds;
    private static double coursePlayTimeSeconds;
    @Getter
    private static double courseBestRunSeconds;
    @Getter
    private static double courseLastRunSeconds;

    public static double getTotalPlayTimeHours() {
        return totalPlayTimeSeconds / 60 / 60;
    }

    public static double getCoursePlayTimeHours() {
        return coursePlayTimeSeconds / 60 / 60;
    }

    static {
        try {
            System.out.println("Calculating total play time");
            for (var file : Files.list(Path.of("obstacle_courses")).toList()) {
                if (!file.toString().endsWith("_play_time.csv")) {
                    continue;
                }

                System.out.println("\tReading file " + file);
                for (var line : Files.readAllLines(file, StandardCharsets.UTF_8)) {
                    if (!line.isEmpty()) {
                        totalPlayTimeSeconds += Double.parseDouble(line);
                    }
                }
            }
            System.out.println("Total play time is " + getTotalPlayTimeHours() + " hours");

            for (var line : Files.readAllLines(playTimePath(), StandardCharsets.UTF_8)) {
                if (!line.isEmpty()) {
                    coursePlayTimeSeconds += Double.parseDouble(line);
                }
            }
            System.out.println("Course play time is " + getCoursePlayTimeHours() + " hours");

            courseBestRunSeconds = -1;
            for (var line : Files.readAllLines(runTimesPath(), StandardCharsets.UTF_8)) {
                if (!line.isEmpty()) {
                    var runTime = Double.parseDouble(line);
                    if (courseBestRunSeconds < 0 || runTime < courseBestRunSeconds) {
                        courseBestRunSeconds = runTime;
                    }
                }
            }
            System.out.println("Course best run is " + courseBestRunSeconds + " seconds");
        } catch (IOException ex) {
            throw new RuntimeException(ex);
        }
    }

    private static Path playTimePath() {
        return Path.of("obstacle_courses", SimManager.course.name + "_play_time.csv");
    }

    private static Path runTimesPath() {
        return Path.of("obstacle_courses", SimManager.course.name + "_run_times.csv");
    }

    public static void savePlayTime() {
        if (ObstacleCourseManager.getRunStartTime().isEmpty())
            return;

        var runTime = Timer.getFPGATimestamp() - ObstacleCourseManager.getRunStartTime().getAsDouble();

        try {
            Files.write(playTimePath(), (runTime + "\n").getBytes(), StandardOpenOption.APPEND, StandardOpenOption.CREATE);
        } catch (IOException ex) {
            throw new RuntimeException(ex);
        }

        totalPlayTimeSeconds += runTime;
        coursePlayTimeSeconds += runTime;
        System.out.println("Total play time is " + getTotalPlayTimeHours() + " hours, course play time is " + getCoursePlayTimeHours() + " hours");
        ObstacleCoursePublisher.updateTimeTracking();
    }

    public static void saveSuccessfulRunTime() {
        assert ObstacleCourseManager.getRunStartTime().isPresent();

        courseLastRunSeconds = Timer.getFPGATimestamp() - ObstacleCourseManager.getRunStartTime().getAsDouble();
        System.out.println("Time: " + courseLastRunSeconds);

        try {
            Files.write(runTimesPath(), (courseLastRunSeconds + "\n").getBytes(), StandardOpenOption.APPEND, StandardOpenOption.CREATE);
        } catch (IOException ex) {
            throw new RuntimeException(ex);
        }

        if (courseLastRunSeconds < courseBestRunSeconds) {
            courseBestRunSeconds = courseLastRunSeconds;
            System.out.println("\tNew course best run");
            ObstacleCoursePublisher.updateTimeTracking();
        }
    }
}
