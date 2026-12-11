"""Draw static GPS evidence for the existing report image gallery."""

from html import escape
import math

from karaburan_navigation_tests.gps_geometry import forbidden_regions, hull


def render_svg(report, config):
    """Show a detailed trace and geographic context without browser rendering."""
    route = report['route']
    samples = report.get('samples', [])
    status = 'PASS' if report['passed'] else 'FAIL'
    parts = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="780" '
        'viewBox="0 0 1200 780">',
        '<rect width="1200" height="780" fill="#f4f7f8"/>',
        '<g font-family="sans-serif" fill="#173042">',
        f'<text x="30" y="36" font-size="24">{status} - {escape(report["scenario"])}</text>',
        '<text x="30" y="68" font-size="16">'
        f'Wall: {report.get("wall_seconds", 0):.1f} s | '
        f'Simulation: {report.get("simulated_seconds", 0):.1f} s | '
        f'Effective factor: {report.get("real_time_factor", 0):.2f}x</text>',
    ]
    points = route['points'] + [[s['x'], s['y']] for s in samples]
    for plan in report.get('plans', []):
        points.extend(plan['points'])
    _panel(parts, 'detail', [30, 110, 790, 535], points, report, config)
    if route['ravensberg']:
        _panel(parts, 'context', [850, 110, 320, 535], config['water_outline'], report, config)
    parts.extend([
        '<text x="30" y="680" font-size="15">'
        'Green: GPS track | Blue: latest Nav2 plan | Amber dashed: GPS waypoint order</text>',
        '<text x="30" y="705" font-size="15">'
        'Red: hull overlap | North is up | Hull checks use world ENU metres</text>',
    ])
    origin = route['origin']
    parts.append('<text x="30" y="730" font-size="14">'
                 f'Origin: {origin["latitude_deg"]:.7f} N, '
                 f'{origin["longitude_deg"]:.7f} E. '
                 'Requested waypoint chords are not a navigable reference path.</text>')
    credit = (config['source']['license'] if route['ravensberg'] else
              'Legacy open-water world; no surveyed island coverage.')
    parts.append(f'<text x="30" y="755" font-size="14">{escape(credit)}</text></g></svg>')
    return '\n'.join(parts)


def _panel(parts, name, rectangle, bounds, report, config):
    x, y, width, height = rectangle
    minimum = [min(p[i] for p in bounds) for i in (0, 1)]
    maximum = [max(p[i] for p in bounds) for i in (0, 1)]
    scale = min((width - 40) / max(12, maximum[0] - minimum[0]),
                (height - 40) / max(12, maximum[1] - minimum[1]))
    centre = [(a + b) / 2 for a, b in zip(minimum, maximum)]

    def project(point):
        return (x + width / 2 + (point[0] - centre[0]) * scale,
                y + height / 2 - (point[1] - centre[1]) * scale)

    def polygon(points, color, extra=''):
        values = ' '.join(f'{a:.2f},{b:.2f}' for a, b in map(project, points))
        parts.append(f'<polygon points="{values}" fill="{color}" {extra}/>')

    def line(points, color, extra=''):
        values = ' '.join(f'{a:.2f},{b:.2f}' for a, b in map(project, points))
        parts.append(f'<polyline points="{values}" fill="none" stroke="{color}" '
                     f'stroke-width="2.5" {extra}/>')

    parts.append(f'<text x="{x}" y="{y - 10}" font-size="16">'
                 f'{"Trace detail" if name == "detail" else "Ravensberg context"} / N ↑</text>')
    parts.append(f'<defs><clipPath id="{name}"><rect x="{x}" y="{y}" '
                 f'width="{width}" height="{height}"/></clipPath></defs>')
    parts.append(f'<g clip-path="url(#{name})"><rect x="{x}" y="{y}" '
                 f'width="{width}" height="{height}" fill="#d5eef5"/>')
    if report['route']['ravensberg']:
        parts.append(f'<rect x="{x}" y="{y}" width="{width}" height="{height}" '
                     'fill="#e6ecd9"/>')
        polygon(config['water_outline'], '#d5eef5', 'stroke="#607846"')
        for island in config['islands']:
            polygon(island['points'], '#8b9b66', f'data-island="{escape(island["id"])}"')
        for _, points in forbidden_regions(config)[len(config['islands']):]:
            polygon(points, '#b9547e', 'fill-opacity="0.5"')
    line(report['route']['points'], '#aa6b00', 'stroke-dasharray="6 5"')
    if report.get('plans'):
        line(report['plans'][-1]['points'], '#2676d2')
    samples = report.get('samples', [])
    line([[s['x'], s['y']] for s in samples], '#09855e')
    for index, point in enumerate(report['route']['points']):
        a, b = project(point)
        parts.append(f'<circle cx="{a:.2f}" cy="{b:.2f}" r="4" fill="white" '
                     'stroke="#aa6b00"/>')
        if name == 'detail':
            parts.append(f'<text x="{a + 7:.2f}" y="{b - 7:.2f}" '
                         f'font-size="13">{index + 1}</text>')
    if samples:
        for sample in (samples[0], samples[-1]):
            polygon(hull(sample, padding=0), '#173042')
            a, b = project([sample['x'], sample['y']])
            dx, dy = math.cos(sample['yaw']) * 12, -math.sin(sample['yaw']) * 12
            parts.append(f'<path d="M {a:.2f} {b:.2f} l {dx:.2f} {dy:.2f}" '
                         'stroke="#173042" stroke-width="3"/>')
    for violation in report.get('violations', []):
        a, b = project([violation['x'], violation['y']])
        parts.append(f'<circle cx="{a:.2f}" cy="{b:.2f}" r="5" fill="#d52d36"/>')
    parts.append('</g>')
