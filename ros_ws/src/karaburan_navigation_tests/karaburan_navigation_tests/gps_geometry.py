"""GPS scenarios and independent swept-hull checks against source polygons."""

import math

from karaburan_simulation.ravensberg_scenario import (
    _navigation_extent_points,
    _segments_intersect,
    point_in_polygon,
)
from navigation.gps_routes import FOUR_POINT_ROUTE, SHUTTLE_ROUTE


def enu(latitude, longitude, origin):
    """Project WGS84 onto the Gazebo world's local tangent plane."""
    def ecef(lat, lon):
        lat, lon = math.radians(lat), math.radians(lon)
        radius = 6378137.0 / math.sqrt(1 - 0.00669437999014 * math.sin(lat) ** 2)
        return (radius * math.cos(lat) * math.cos(lon),
                radius * math.cos(lat) * math.sin(lon),
                radius * (1 - 0.00669437999014) * math.sin(lat))

    lat, lon = origin['latitude_deg'], origin['longitude_deg']
    dx, dy, dz = (a - b for a, b in zip(ecef(latitude, longitude), ecef(lat, lon)))
    lat, lon = math.radians(lat), math.radians(lon)
    return [-math.sin(lon) * dx + math.cos(lon) * dy,
            -math.sin(lat) * math.cos(lon) * dx
            - math.sin(lat) * math.sin(lon) * dy + math.cos(lat) * dz]


def geographic(x, y, origin):
    """Invert the short-distance ENU projection with a bounded Newton solve."""
    lat, lon = origin['latitude_deg'], origin['longitude_deg']
    for _ in range(5):
        east, north = enu(lat, lon, origin)
        lat += math.degrees((y - north) / 6378137.0)
        lon += math.degrees((x - east) / (6378137.0 * math.cos(math.radians(lat))))
    return [lat, lon]


def scenario(name, config):
    """Return finite waypoints and a spawn pose in the matching world."""
    origin = config['coordinates']['origin'].copy()
    if name == 'gps_shuttle_full':
        origin.update(latitude_deg=SHUTTLE_ROUTE[0][0], longitude_deg=SHUTTLE_ROUTE[0][1])
        route = SHUTTLE_ROUTE + SHUTTLE_ROUTE[:1]
    elif name == 'gps_ravensberg_full':
        route = FOUR_POINT_ROUTE + FOUR_POINT_ROUTE[:1]
    elif name == 'gps_smoke':
        # Two short successive GPS goals, not a scaled claim of route coverage.
        route = [geographic(-119.0, 0.0, origin), geographic(-117.5, 0.0, origin)]
    else:
        raise ValueError(f'Unknown GPS scenario: {name}')
    points = [enu(*point, origin) for point in route]
    start = [-120.0, 0.0] if name == 'gps_smoke' else points[0]
    yaw = math.atan2(points[1][1] - start[1], points[1][0] - start[0])
    return {'name': name, 'origin': origin, 'route': route, 'points': points,
            'start': [*start, yaw], 'ravensberg': name != 'gps_shuttle_full'}


def hull(pose, padding=0.04):
    """Return the padded 0.56 x 0.30 m Nav2 hull plus a sweep sampling margin."""
    cosine, sine = math.cos(pose['yaw']), math.sin(pose['yaw'])
    return [[pose['x'] + cosine * x - sine * y,
             pose['y'] + sine * x + cosine * y]
            for x, y in ((0.28 + padding, 0.15 + padding),
                         (0.28 + padding, -0.15 - padding),
                         (-0.28 - padding, -0.15 - padding),
                         (-0.28 - padding, 0.15 + padding))]


def edges(polygon):
    """Iterate closed polygon edges."""
    return zip(polygon, polygon[1:] + polygon[:1])


def map_basis(points):
    """Reject partially initialized geographic service responses before replaying plans."""
    origin, east, north = points
    axes = [[(point[i] - origin[i]) / 10 for i in (0, 1)] for point in (east, north)]
    determinant = axes[0][0] * axes[1][1] - axes[0][1] * axes[1][0]
    if (not all(math.isfinite(v) for point in points for v in point)
            or not 0.95 < determinant < 1.05
            or any(not 0.95 < math.hypot(*axis) < 1.05 for axis in axes)
            or abs(sum(a * b for a, b in zip(*axes))) > 0.05):
        return None
    return origin, *axes


def overlaps(first, second):
    """Test general polygons, including edge crossings and full containment."""
    if any(max(p[i] for p in first) < min(p[i] for p in second)
           or max(p[i] for p in second) < min(p[i] for p in first) for i in (0, 1)):
        return False
    return (any(_segments_intersect(a, b, c, d)
                for a, b in edges(first) for c, d in edges(second))
            or point_in_polygon(first[0], second)
            or point_in_polygon(second[0], first))


def forbidden_regions(config):
    """Include every retained island and scenario navigation margin."""
    regions = [(island['id'], island['points']) for island in config['islands']]
    for obj in config.get('scenario_objects', []):
        regions.append((obj['id'], _navigation_extent_points(obj)))
    return regions


def swept_violations(samples, config):
    """Check hulls every 5 cm / 0.05 rad, including land without collisions."""
    regions = forbidden_regions(config)
    outline = config['water_outline']
    violations = []
    previous = None
    for index, current in enumerate(samples):
        first = previous or current
        delta_yaw = math.atan2(math.sin(current['yaw'] - first['yaw']),
                               math.cos(current['yaw'] - first['yaw']))
        distance = math.hypot(current['x'] - first['x'], current['y'] - first['y'])
        steps = max(1, math.ceil(distance / 0.05),
                    math.ceil(abs(delta_yaw) / 0.05))
        for step in range(steps + 1):
            ratio = step / steps
            pose = {key: first[key] + (current[key] - first[key]) * ratio for key in ('x', 'y')}
            pose['yaw'] = first['yaw'] + delta_yaw * ratio
            box = hull(pose)
            hit = next((name for name, polygon in regions if overlaps(box, polygon)), None)
            if not all(point_in_polygon(point, outline) for point in box) or any(
                    _segments_intersect(a, b, c, d) for a, b in edges(box)
                    for c, d in edges(outline)):
                hit = 'shoreline'
            if hit:
                violations.append({'sample': index, 'time': current.get('time', 0),
                                   'x': pose['x'], 'y': pose['y'], 'object': hit})
                break
        previous = current
    return violations
