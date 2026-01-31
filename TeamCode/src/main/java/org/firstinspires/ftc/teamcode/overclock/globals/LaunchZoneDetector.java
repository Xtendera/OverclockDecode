package org.firstinspires.ftc.teamcode.overclock.globals;

import com.pedropathing.follower.Follower;

public class LaunchZoneDetector {
    private final double robotWidth;
    private final double robotHeight;

    // Define the two launch zones as triangles
    private static final double[][] ZONE_1 = {{143, 141.5}, {72, 72}, {0, 142.5}};
    private static final double[][] ZONE_2 = {{48, 0}, {72, 24}, {96, 0}};

    private double robotX = 0.0f;
    private double robotY = 0.0f;
    private double heading = 0.0f;

    public void update(double robotX, double robotY, double heading) {
        this.robotX = robotX;
        this.robotY = robotY;
        this.heading = heading;
    }

    /**
     * Creates a LaunchZoneDetector for a robot with given dimensions.
     * @param width Robot width (parallel with X-axis when heading = 0)
     * @param height Robot height (parallel with Y-axis when heading = 0)
     */
    public LaunchZoneDetector(double width, double height) {
        this.robotWidth = width;
        this.robotHeight = height;
    }

    /**
     * Checks if the robot is in either launch zone.
     * @param robotX X coordinate of robot center
     * @param robotY Y coordinate of robot center
     * @param heading Robot heading in radians (0 = pointing left/negative X)
     * @return true if robot intersects with either launch zone
     */
    public boolean isInLaunchZone(double robotX, double robotY, double heading) {
        update(robotX, robotY, heading);
        return isInZone(robotX, robotY, heading, ZONE_1) ||
                isInZone(robotX, robotY, heading, ZONE_2);
    }

    public boolean isInLaunchZone() {
        update(robotX, robotY, heading);
        return isInZone(robotX, robotY, heading, ZONE_1) ||
                isInZone(robotX, robotY, heading, ZONE_2);
    }

    public boolean isInCloseZone(double robotX, double robotY, double heading) {
        update(robotX, robotY, heading);
        return isInZone(robotX, robotY, heading, ZONE_1);
    }

    public boolean isInFarZone(double robotX, double robotY, double heading) {
        update(robotX, robotY, heading);
        return isInZone(robotX, robotY, heading, ZONE_2);
    }

    /**
     * Checks if the robot intersects with a specific triangular zone.
     */
    private boolean isInZone(double robotX, double robotY, double heading, double[][] zone) {
        // Get the four corners of the robot
        double[][] robotCorners = getRobotCorners(robotX, robotY, heading);

        // Check if any robot corner is inside the triangle
        for (double[] corner : robotCorners) {
            if (isPointInTriangle(corner[0], corner[1], zone)) {
                return true;
            }
        }

        // Check if any triangle vertex is inside the robot
        for (double[] vertex : zone) {
            if (isPointInRotatedRectangle(vertex[0], vertex[1], robotX, robotY, heading)) {
                return true;
            }
        }

        // Check if any robot edge intersects any triangle edge
        for (int i = 0; i < 4; i++) {
            double[] p1 = robotCorners[i];
            double[] p2 = robotCorners[(i + 1) % 4];

            for (int j = 0; j < 3; j++) {
                double[] p3 = zone[j];
                double[] p4 = zone[(j + 1) % 3];

                if (segmentsIntersect(p1[0], p1[1], p2[0], p2[1],
                        p3[0], p3[1], p4[0], p4[1])) {
                    return true;
                }
            }
        }

        return false;
    }

    /**
     * Gets the four corners of the robot given its center position and heading.
     */
    private double[][] getRobotCorners(double centerX, double centerY, double heading) {
        double halfWidth = robotWidth / 2.0;
        double halfHeight = robotHeight / 2.0;

        // Local corners (before rotation)
        double[][] localCorners = {
                {-halfWidth, -halfHeight},
                {halfWidth, -halfHeight},
                {halfWidth, halfHeight},
                {-halfWidth, halfHeight}
        };

        double[][] worldCorners = new double[4][2];
        double cosH = Math.cos(heading);
        double sinH = Math.sin(heading);

        for (int i = 0; i < 4; i++) {
            double localX = localCorners[i][0];
            double localY = localCorners[i][1];

            // Rotate and translate to world coordinates
            worldCorners[i][0] = centerX + localX * cosH - localY * sinH;
            worldCorners[i][1] = centerY + localX * sinH + localY * cosH;
        }

        return worldCorners;
    }

    /**
     * Checks if a point is inside a triangle using barycentric coordinates.
     */
    private boolean isPointInTriangle(double px, double py, double[][] triangle) {
        double x1 = triangle[0][0], y1 = triangle[0][1];
        double x2 = triangle[1][0], y2 = triangle[1][1];
        double x3 = triangle[2][0], y3 = triangle[2][1];

        double denominator = ((y2 - y3) * (x1 - x3) + (x3 - x2) * (y1 - y3));
        if (Math.abs(denominator) < 1e-10) return false; // Degenerate triangle

        double a = ((y2 - y3) * (px - x3) + (x3 - x2) * (py - y3)) / denominator;
        double b = ((y3 - y1) * (px - x3) + (x1 - x3) * (py - y3)) / denominator;
        double c = 1 - a - b;

        return a >= 0 && a <= 1 && b >= 0 && b <= 1 && c >= 0 && c <= 1;
    }

    /**
     * Checks if a point is inside the rotated rectangle (robot).
     */
    private boolean isPointInRotatedRectangle(double px, double py,
                                              double centerX, double centerY, double heading) {
        // Transform point to robot's local coordinate frame
        double dx = px - centerX;
        double dy = py - centerY;

        double cosH = Math.cos(-heading);
        double sinH = Math.sin(-heading);

        double localX = dx * cosH - dy * sinH;
        double localY = dx * sinH + dy * cosH;

        // Check if within axis-aligned bounds
        return Math.abs(localX) <= robotWidth / 2.0 &&
                Math.abs(localY) <= robotHeight / 2.0;
    }

    /**
     * Checks if two line segments intersect.
     */
    private boolean segmentsIntersect(double x1, double y1, double x2, double y2,
                                      double x3, double y3, double x4, double y4) {
        double denominator = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);

        if (Math.abs(denominator) < 1e-10) {
            return false; // Parallel or coincident
        }

        double t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / denominator;
        double u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / denominator;

        return t >= 0 && t <= 1 && u >= 0 && u <= 1;
    }
}