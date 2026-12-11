import math
from pymavlink import mavwp

EARTH_RADIUS_M = 6371000.0
GRAVITY = 9.81


def read_target_from_waypoints(filepath: str) -> tuple[float, float, float]:
    """
    Reads the target waypoint from a Mission Planner .waypoints file
    using pymavlink's MAVWPLoader.
    """
    wp_loader = mavwp.MAVWPLoader()
    wp_loader.load(filepath)

    # Index 0 is usually Home; Index 1 is the first mission waypoint (the target)
    if wp_loader.count() < 2:
        raise ValueError("payload.waypoints must contain Home (0) and Target (1).")

    target_wp = wp_loader.wp(1)
    return target_wp.x, target_wp.y, target_wp.z  # lat, lon, alt


def offset_gps_point(lat_deg: float, lon_deg: float, distance_m: float, bearing_deg: float) -> tuple[float, float]:
    """
    Calculates a destination GPS coordinate given a start point,
    distance in meters, and true bearing in degrees.
    """
    lat1 = math.radians(lat_deg)
    lon1 = math.radians(lon_deg)
    bearing = math.radians(bearing_deg)
    angular_dist = distance_m / EARTH_RADIUS_M

    lat2 = math.asin(
        math.sin(lat1) * math.cos(angular_dist)
        + math.cos(lat1) * math.sin(angular_dist) * math.cos(bearing)
    )

    lon2 = lon1 + math.atan2(
        math.sin(bearing) * math.sin(angular_dist) * math.cos(lat1),
        math.cos(angular_dist) - math.sin(lat1) * math.sin(lat2),
    )

    return math.degrees(lat2), (math.degrees(lon2) + 540) % 360 - 180


def calculate_release_point(
    target_lat: float,
    target_lon: float,
    approach_bearing_deg: float,
    drop_alt_m: float,
    airspeed_ms: float,
    wind_speed_ms: float = 0.0,
    wind_from_deg: float = 0.0,
    servo_delay_s: float = 0.0,
) -> dict:
    """
    Computes the exact GPS coordinates where the UAV must trigger payload release.
    """
    if drop_alt_m <= 0:
        raise ValueError("Drop altitude must be greater than 0 meters.")

    # 1. Fall time + any mechanical servo actuation delay
    t_fall = math.sqrt((2.0 * drop_alt_m) / GRAVITY) + servo_delay_s

    # 2. Ground speed calculation accounting for wind along track
    approach_rad = math.radians(approach_bearing_deg)
    wind_from_rad = math.radians(wind_from_deg)
    tailwind_ms = -wind_speed_ms * math.cos(wind_from_rad - approach_rad)
    ground_speed_ms = max(1.0, airspeed_ms + tailwind_ms)

    # 3. Forward lead distance
    lead_distance_m = ground_speed_ms * t_fall

    # 4. Project backward from the target along the reverse approach heading
    reverse_bearing_deg = (approach_bearing_deg + 180.0) % 360.0
    release_lat, release_lon = offset_gps_point(
        target_lat, target_lon, lead_distance_m, reverse_bearing_deg
    )

    return {
        "release_lat": release_lat,
        "release_lon": release_lon,
        "release_alt": drop_alt_m,
        "lead_distance_m": round(lead_distance_m, 2),
        "t_fall_s": round(t_fall, 2),
        "ground_speed_ms": round(ground_speed_ms, 2),
    }


if __name__ == "__main__":
    # Example test matching a typical ArduPlane SITL run
    target_lat, target_lon = 30.084500, 31.345200
    result = calculate_release_point(
        target_lat=target_lat,
        target_lon=target_lon,
        approach_bearing_deg=90.0,  # Flying due East toward target
        drop_alt_m=50.0,            # 50 meters AGL
        airspeed_ms=18.0,           # 18 m/s (~65 km/h) cruise speed
        wind_speed_ms=3.0,          # 3 m/s wind
        wind_from_deg=270.0,        # Wind blowing from West (pure tailwind)
        servo_delay_s=0.15,         # 150ms servo mechanical lag
    )
    print(result)