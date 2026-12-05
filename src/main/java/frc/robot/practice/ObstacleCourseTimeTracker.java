package frc.robot.practice;

import edu.wpi.first.wpilibj.Timer;
import frc.robot.SimManager;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;

public class ObstacleCourseTimeTracker {
    public static void savePlayTime() {
        if (ObstacleCourseManager.getRunStartTime().isEmpty())
            return;

        var runTime = Timer.getFPGATimestamp() - ObstacleCourseManager.getRunStartTime().getAsDouble();
        try {
            Files.write(Path.of("obstacle_courses", SimManager.course.name + "_play_time.csv"), (runTime + "\n").getBytes(), StandardOpenOption.APPEND, StandardOpenOption.CREATE);
        } catch (IOException ex) {
            throw new RuntimeException(ex);
        }
    }

    public static void saveSuccessfulRunTime() {
        assert ObstacleCourseManager.getRunStartTime().isPresent();
        var runTime = Timer.getFPGATimestamp() - ObstacleCourseManager.getRunStartTime().getAsDouble();
        System.out.println("Time: " + runTime);
        try {
            Files.write(Path.of("obstacle_courses", SimManager.course.name + "_run_times.csv"), (runTime + "\n").getBytes(), StandardOpenOption.APPEND, StandardOpenOption.CREATE);
        } catch (IOException ex) {
            throw new RuntimeException(ex);
        }
    }
}
