#!/usr/bin/env python3
from pymavlink import mavutil


class Drone:
    def __init__(self, servo_channel=9, servo_release_pwm=1900, servo_hold_pwm=1100):
        # MAVLink command IDs
        self.CMD_NAV_WAYPOINT = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT          # 16
        self.CMD_NAV_TAKEOFF = mavutil.mavlink.MAV_CMD_NAV_TAKEOFF            # 22
        self.CMD_NAV_RETURN_TO_LAUNCH = mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH  # 20
        self.CMD_DO_SET_SERVO = mavutil.mavlink.MAV_CMD_DO_SET_SERVO          # 183
        self.CMD_FENCE_INCLUSION = 5001  # MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION

        # Coordinate frames
        self.FRAME_GLOBAL_REL_ALT = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT  # 3
        self.FRAME_MISSION = mavutil.mavlink.MAV_FRAME_MISSION                      # 2

        # Payload mechanism defaults
        self.servo_channel = servo_channel
        self.servo_release_pwm = servo_release_pwm
        self.servo_hold_pwm = servo_hold_pwm

        self.mission_items = []
        self.fence_items = []

    def _format_wpl_line(self, index, current, frame, command, p1, p2, p3, p4, lat, lon, alt, autocontinue=1):
        """Formats a single line according to the QGC WPL 110 specification."""
        return (
            f"{index}\t{current}\t{frame}\t{command}\t"
            f"{p1:.6f}\t{p2:.6f}\t{p3:.6f}\t{p4:.6f}\t"
            f"{lat:.7f}\t{lon:.7f}\t{alt:.2f}\t{autocontinue}\n"
        )

    def build_mission(self, home_coords, approach_waypoints, release_point, post_drop_waypoints=None, rtl_after=True):
        """
        Assembles the complete mission in exact sequence:
        Home -> Takeoff -> Straight-Line Approach -> Release Point -> DO_SET_SERVO -> Post-Drop/RTL.
        
        :param home_coords: tuple (lat, lon, alt)
        :param approach_waypoints: list of tuples [(lat, lon, alt), ...] from Role 3 (Nadeen)
        :param release_point: tuple (lat, lon, alt) from Role 2 (Ahmad)
        :param post_drop_waypoints: optional list of tuples [(lat, lon, alt), ...]
        :param rtl_after: bool, whether to append RTL at the end
        """
        self.mission_items = []
        idx = 0

        # 0: Home Location (Required as index 0 in QGC WPL 110)
        h_lat, h_lon, h_alt = home_coords
        self.mission_items.append(
            self._format_wpl_line(idx, 1, 0, self.CMD_NAV_WAYPOINT, 0, 0, 0, 0, h_lat, h_lon, h_alt)
        )
        idx += 1

        # 1: Ensure payload servo is locked/closed before takeoff
        self.mission_items.append(
            self._format_wpl_line(idx, 0, self.FRAME_MISSION, self.CMD_DO_SET_SERVO,
                                  self.servo_channel, self.servo_hold_pwm, 0, 0, 0, 0, 0)
        )
        idx += 1

        # 2: Takeoff to the altitude of the first approach waypoint
        first_alt = approach_waypoints[0][2] if approach_waypoints else release_point[2]
        self.mission_items.append(
            self._format_wpl_line(idx, 0, self.FRAME_GLOBAL_REL_ALT, self.CMD_NAV_TAKEOFF,
                                  15.0, 0, 0, 0, h_lat, h_lon, first_alt)
        )
        idx += 1

        # 3..N: Straight-line approach waypoints (from Role 3)
        # Acceptance radius set to 2.0m (param2) so UAV tracks the straight line tightly without cutting corners
        for wp in approach_waypoints:
            lat, lon, alt = wp
            self.mission_items.append(
                self._format_wpl_line(idx, 0, self.FRAME_GLOBAL_REL_ALT, self.CMD_NAV_WAYPOINT,
                                      0.0, 2.0, 0.0, 0.0, lat, lon, alt)
            )
            idx += 1

        # Release Point Waypoint (from Role 2)
        r_lat, r_lon, r_alt = release_point
        self.mission_items.append(
            self._format_wpl_line(idx, 0, self.FRAME_GLOBAL_REL_ALT, self.CMD_NAV_WAYPOINT,
                                  0.0, 1.5, 0.0, 0.0, r_lat, r_lon, r_alt)
        )
        idx += 1

        # Payload Release Command (triggers immediately upon reaching Release Point)
        self.mission_items.append(
            self._format_wpl_line(idx, 0, self.FRAME_MISSION, self.CMD_DO_SET_SERVO,
                                  self.servo_channel, self.servo_release_pwm, 0, 0, 0, 0, 0)
        )
        idx += 1

        # Optional post-drop clearance waypoints
        if post_drop_waypoints:
            for wp in post_drop_waypoints:
                lat, lon, alt = wp
                self.mission_items.append(
                    self._format_wpl_line(idx, 0, self.FRAME_GLOBAL_REL_ALT, self.CMD_NAV_WAYPOINT,
                                          0.0, 3.0, 0.0, 0.0, lat, lon, alt)
                )
                idx += 1

        # Return to Launch
        if rtl_after:
            self.mission_items.append(
                self._format_wpl_line(idx, 0, self.FRAME_GLOBAL_REL_ALT, self.CMD_NAV_RETURN_TO_LAUNCH,
                                      0, 0, 0, 0, 0, 0, 0)
            )
            idx += 1

        return self.mission_items

    def write_waypoints_file(self, filename="mission_straight_drop.waypoints"):
        """Writes the compiled mission items to a QGC WPL 110 .waypoints file."""
        if not self.mission_items:
            raise ValueError("Mission is empty. Call build_mission() before writing the file.")

        with open(filename, "w", encoding="utf-8") as f:
            f.write("QGC WPL 110\n")
            for line in self.mission_items:
                f.write(line)
        print(f"[Mission Builder] Saved {len(self.mission_items)} mission items to '{filename}'.")

    def build_and_write_geofence(self, polygon_vertices, filename="geofence.waypoints"):
        """
        Generates a polygon inclusion geofence file in QGC WPL 110 format.
        
        :param polygon_vertices: list of (lat, lon) tuples defining the allowed boundary
        :param filename: output filename for the geofence
        """
        if len(polygon_vertices) < 3:
            raise ValueError("A polygon geofence requires at least 3 vertices.")

        vertex_count = len(polygon_vertices)
        self.fence_items = []

        # Index 0: Home/Origin reference (required by QGC WPL parser)
        ref_lat, ref_lon = polygon_vertices[0]
        self.fence_items.append(
            self._format_wpl_line(0, 1, 0, self.CMD_NAV_WAYPOINT, 0, 0, 0, 0, ref_lat, ref_lon, 0.0)
        )

        # Vertices 1..N using MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION (5001)
        # param1 holds the total number of vertices in the polygon
        for i, (lat, lon) in enumerate(polygon_vertices, start=1):
            self.fence_items.append(
                self._format_wpl_line(i, 0, self.FRAME_GLOBAL_REL_ALT, self.CMD_FENCE_INCLUSION,
                                      float(vertex_count), 0, 0, 0, lat, lon, 0.0)
            )

        with open(filename, "w", encoding="utf-8") as f:
            f.write("QGC WPL 110\n")
            for line in self.fence_items:
                f.write(line)
        print(f"[Mission Builder] Saved {vertex_count}-vertex geofence to '{filename}'.")


def main(args=None):
    # Initialize Mission Builder (adjust servo_channel/PWM to match your airframe setup)
    builder = Drone(servo_channel=9, servo_release_pwm=1900, servo_hold_pwm=1100)

    # --- Sample Data (Replace with actual outputs from Roles 1, 2, and 3) ---
    home = (30.0444000, 31.2357000, 0.0)

    # Straight-line approach waypoints from Role 3 (Nadeen Mostafa)
    straight_line_wps = [
        (30.0450000, 31.2360000, 30.0),
        (30.0455000, 31.2363000, 30.0),
        (30.0460000, 31.2366000, 30.0),
    ]

    # Calculated drop/release point from Role 2 (Ahmad Alarabi)
    release_wp = (30.0465000, 31.2369000, 30.0)

    # Geofence boundary vertices validated by Role 1 (Mohamed Hussam)
    fence_polygon = [
        (30.0435000, 31.2345000),
        (30.0480000, 31.2345000),
        (30.0480000, 31.2385000),
        (30.0435000, 31.2385000),
    ]

    # 1. Build and export the .waypoints mission file
    builder.build_mission(
        home_coords=home,
        approach_waypoints=straight_line_wps,
        release_point=release_wp,
        rtl_after=True
    )
    builder.write_waypoints_file("final_mission.waypoints")

    # 2. Build and export the geofence file
    builder.build_and_write_geofence(fence_polygon, filename="mission_fence.waypoints")


if __name__ == "__main__":
    main()
