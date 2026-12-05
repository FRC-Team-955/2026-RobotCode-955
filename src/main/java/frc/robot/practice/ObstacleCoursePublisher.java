package frc.robot.practice;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import frc.robot.SimManager;
import org.dyn4j.dynamics.Body;
import org.ironmaple.utils.mathutils.GeometryConvertor;

import java.util.ArrayList;
import java.util.List;

public class ObstacleCoursePublisher {
    private static final Pose3d countdownThreeLeft = new Pose3d(4, 4.5, 2, new Rotation3d(0.0, -Math.PI / 2.0, 0.0));
    private static final Pose3d countdownTwoLeft = new Pose3d(4, 4, 2, new Rotation3d(0.0, -Math.PI / 2.0, 0.0));
    private static final Pose3d countdownOneLeft = new Pose3d(4, 3.5, 2, new Rotation3d(0.0, -Math.PI / 2.0, 0.0));

    private static final StructArrayPublisher<Pose3d> testPointsPublisher = NetworkTableInstance.getDefault()
            .getStructArrayTopic("/AdvantageKit/RealOutputs/ObstacleCourse/TestPoints", Pose3d.struct)
            .publish();
    private static final StructArrayPublisher<Pose3d> countdownPointsPublisher = NetworkTableInstance.getDefault()
            .getStructArrayTopic("/AdvantageKit/RealOutputs/ObstacleCourse/CountdownPoints", Pose3d.struct)
            .publish();
    private static final StructArrayPublisher<Pose3d> waypointsPublisher = NetworkTableInstance.getDefault()
            .getStructArrayTopic("/AdvantageKit/RealOutputs/ObstacleCourse/Waypoints", Pose3d.struct)
            .publish();
    private static final StructPublisher<Pose3d> startPublisher = NetworkTableInstance.getDefault()
            .getStructTopic("/AdvantageKit/RealOutputs/ObstacleCourse/StartPoint", Pose3d.struct)
            .publish();
    private static final StructPublisher<Pose3d> endPublisher = NetworkTableInstance.getDefault()
            .getStructTopic("/AdvantageKit/RealOutputs/ObstacleCourse/EndPoint", Pose3d.struct)
            .publish();
    private static final DoublePublisher totalPlayTimeHoursPublisher = NetworkTableInstance.getDefault()
            .getDoubleTopic("/AdvantageKit/RealOutputs/ObstacleCourse/TotalPlayTimeHours")
            .publish();
    private static final DoublePublisher coursePlayTimeHoursPublisher = NetworkTableInstance.getDefault()
            .getDoubleTopic("/AdvantageKit/RealOutputs/ObstacleCourse/CoursePlayTimeHours")
            .publish();
    private static final DoublePublisher courseBestRunSecondsPublisher = NetworkTableInstance.getDefault()
            .getDoubleTopic("/AdvantageKit/RealOutputs/ObstacleCourse/CourseBestRunSeconds")
            .publish();
    private static final DoublePublisher courseLastRunSecondsPublisher = NetworkTableInstance.getDefault()
            .getDoubleTopic("/AdvantageKit/RealOutputs/ObstacleCourse/CourseLastRunSeconds")
            .publish();

    static {
        testPointsPublisher.set(new Pose3d[0]);
        countdownPointsPublisher.set(new Pose3d[0]);
        updateWaypoints();
        startPublisher.set(marker(SimManager.course.start));
        endPublisher.set(marker(SimManager.course.end));
        updateTimeTracking();
    }

    private static Pose3d testPoint(double x, double y) {
        return new Pose3d(x, y, 0, new Rotation3d(0.0, -Math.PI / 2.0, 0.0));
    }

    private static Pose3d marker(Translation2d t) {
        return new Pose3d(t.getX(), t.getY(), 0, new Rotation3d(0.0, Math.PI / 2.0, 0.0));
    }

    public static void updateWaypoints() {
        List<Pose3d> toPublish;
        var lastWaypoint = ObstacleCourseManager.getLastWaypoint();
        if (lastWaypoint.isEmpty()) {
            toPublish = SimManager.course.waypoints
                    .stream()
                    .map(waypoint -> marker(waypoint.position()))
                    .toList();
        } else {
            toPublish = new ArrayList<>();
            for (var waypoint : SimManager.course.waypoints) {
                if (waypoint.index() > lastWaypoint.getAsLong()) {
                    toPublish.add(marker(waypoint.position()));
                }
            }
        }
        waypointsPublisher.set(toPublish.toArray(Pose3d[]::new));
    }

    public static void updateTestPoints(List<Body> physicsBodies) {
        List<Pose3d> testPoints = new ArrayList<>();

        final double edgePointSpacing = 0.5;
        // Top and bottom edges
        for (double y = 0.0; y <= SimManager.course.size.getY(); y += edgePointSpacing) {
            testPoints.add(testPoint(0, y));
            testPoints.add(testPoint(SimManager.course.size.getX(), y));
        }
        // Side edges
        for (double x = edgePointSpacing; x < SimManager.course.size.getX(); x += edgePointSpacing) {
            testPoints.add(testPoint(x, 0));
            testPoints.add(testPoint(x, SimManager.course.size.getY()));
        }

        // Scan for obstacles
        final double obstaclePointSpacing = 0.05;
        for (double x = 0.0; x <= SimManager.course.size.getX(); x += obstaclePointSpacing) {
            for (double y = 0.0; y <= SimManager.course.size.getY(); y += obstaclePointSpacing) {
                for (var body : physicsBodies) {
                    var bodyPose = GeometryConvertor.toWpilibPose2d(body.getTransform());
                    var testPoint = new Translation2d(
                            x - bodyPose.getX(),
                            y - bodyPose.getY()
                    ).rotateBy(bodyPose.getRotation().unaryMinus());
                    for (var fixture : body.getFixtures()) {
                        if (fixture.getShape().contains(GeometryConvertor.toDyn4jVector2(testPoint))) {
                            testPoints.add(testPoint(x, y));
                        }
                    }
                }
            }
        }
        testPointsPublisher.set(testPoints.toArray(Pose3d[]::new));
    }

    public static void hideCountdown() {
        countdownPointsPublisher.set(new Pose3d[0]);
    }

    public static void updateCountdown(double timeElapsed) {
        if (timeElapsed < ObstacleCourseManager.getCountdownTime() / 3.0)
            countdownPointsPublisher.set(new Pose3d[]{countdownThreeLeft, countdownTwoLeft, countdownOneLeft});
        else if (timeElapsed < 2 * ObstacleCourseManager.getCountdownTime() / 3.0)
            countdownPointsPublisher.set(new Pose3d[]{countdownTwoLeft, countdownOneLeft});
        else countdownPointsPublisher.set(new Pose3d[]{countdownOneLeft});
    }

    public static void updateTimeTracking() {
        totalPlayTimeHoursPublisher.set(ObstacleCourseTimeTracker.getTotalPlayTimeHours());
        coursePlayTimeHoursPublisher.set(ObstacleCourseTimeTracker.getCoursePlayTimeHours());
        courseBestRunSecondsPublisher.set(ObstacleCourseTimeTracker.getCourseBestRunSeconds());
        courseLastRunSecondsPublisher.set(ObstacleCourseTimeTracker.getCourseLastRunSeconds());
    }
}
