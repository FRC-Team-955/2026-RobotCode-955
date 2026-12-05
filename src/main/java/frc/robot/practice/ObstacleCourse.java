package frc.robot.practice;

import com.google.gson.Gson;
import edu.wpi.first.math.geometry.Translation2d;

import java.io.Reader;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;

public class ObstacleCourse {
    public record Ellipse(Translation2d position, double width, double height, double rotation) {}

    public record Rectangle(Translation2d position, double width, double height, double rotation) {}

    public record Waypoint(Translation2d position, long index) {}

    public final String name;
    public final Translation2d size;
    public final Translation2d start;
    public final Translation2d end;
    public final List<Waypoint> waypoints = new ArrayList<>();
    public final List<Rectangle> rectangles = new ArrayList<>();
    public final List<Ellipse> ellipses = new ArrayList<>();

    public ObstacleCourse(String name) {
        this.name = name;
        try {
            Gson gson = new Gson();

            Translation2d start = null;
            Translation2d end = null;

            try (Reader reader = Files.newBufferedReader(Path.of("obstacle_courses", name + ".obstaclemap"))) {
                var data = gson.fromJson(reader, EncodedObstacleCourse.class);

                if (data.size.length != 2)
                    throw new Exception("Bad size length");
                size = new Translation2d(data.size[0], data.size[1]);

                for (var entry : data.features) {
                    var x = (double) entry.get("x");
                    var y = (double) entry.get("y");
                    switch ((String) entry.get("type")) {
                        case "start" -> start = new Translation2d(x, y);
                        case "end" -> end = new Translation2d(x, y);
                        case "waypoint" -> {
                            var index = Math.round((double) entry.get("index"));

                            if (index < 0)
                                throw new Exception("Bad waypoint index");

                            for (var waypoint : waypoints) {
                                if (waypoint.index() == index) {
                                    throw new Exception("Duplicate waypoint index");
                                }
                            }

                            waypoints.add(new Waypoint(new Translation2d(x, y), index));
                        }
                        case "rectangle" -> {
                            var width = (double) entry.get("width");
                            var height = (double) entry.get("height");
                            var rotation = (double) entry.get("rotation");
                            rectangles.add(new Rectangle(new Translation2d(x, y), width, height, rotation));
                        }
                        case "ellipse" -> {
                            var width = (double) entry.get("width");
                            var height = (double) entry.get("height");
                            var rotation = (double) entry.get("rotation");
                            ellipses.add(new Ellipse(new Translation2d(x, y), width, height, rotation));
                        }
                        default -> throw new Exception("Unknown type: " + entry.get("type"));
                    }
                }
            }

            if (start == null || end == null) {
                throw new Exception("Start or end is missing");
            } else {
                this.start = start;
                this.end = end;
            }
        } catch (Exception ex) {
            throw new RuntimeException(ex);
        }
    }

    private static class EncodedObstacleCourse {
        private double[] size;
        private Map<String, ?>[] features;
    }
}
