"""Deterministic generator for the 5-Zone Diagnostic Circuit Gazebo track texture."""

import argparse
import math
import os

from PIL import Image, ImageDraw, ImageFont


BOARD_SIZE_M = 10.0
IMG_SIZE_PX = 4096
LINE_WIDTH_M = 0.055


def world_to_px(x_m: float, y_m: float, size_px: int = IMG_SIZE_PX) -> tuple[float, float]:
    """Convert Gazebo world (x, y) meters to image pixel (u, v) coordinates."""
    half = BOARD_SIZE_M / 2.0
    px = ((x_m + half) / BOARD_SIZE_M) * (size_px - 1)
    py = ((half - y_m) / BOARD_SIZE_M) * (size_px - 1)
    return (px, py)


def advance_line(
    x: float, y: float, heading: float, length: float, samples: int = 40
) -> tuple[list[tuple[float, float]], float, float, float]:
    """Sample a straight segment and return points plus end pose."""
    pts = [
        (x + (length * i / samples) * math.cos(heading), y + (length * i / samples) * math.sin(heading))
        for i in range(samples + 1)
    ]
    return pts, pts[-1][0], pts[-1][1], heading


def advance_arc(
    x: float, y: float, heading: float, radius: float, delta_angle: float, samples: int = 60
) -> tuple[list[tuple[float, float]], float, float, float]:
    """Sample a tangent-continuous circular arc and return points plus end pose."""
    if delta_angle >= 0.0:
        cx = x - radius * math.sin(heading)
        cy = y + radius * math.cos(heading)
        a0 = heading - math.pi / 2.0
    else:
        cx = x + radius * math.sin(heading)
        cy = y - radius * math.cos(heading)
        a0 = heading + math.pi / 2.0

    pts = []
    for i in range(samples + 1):
        a = a0 + delta_angle * (i / samples)
        pts.append((cx + radius * math.cos(a), cy + radius * math.sin(a)))
    return pts, pts[-1][0], pts[-1][1], heading + delta_angle


def build_circuit_strokes() -> list[list[tuple[float, float]]]:
    """Construct the closed 5-Zone Diagnostic Circuit as two continuous black strokes around the gap."""
    stroke_a: list[tuple[float, float]] = []
    stroke_b: list[tuple[float, float]] = []

    x, y, h = -1.90, -3.20, 0.0
    # Zone 1: Long Straightaway (y = -3.20, x in [-1.90, +1.80])
    pts, x, y, h = advance_line(x, y, h, 3.70)
    stroke_a.extend(pts)

    # Zone 2: Wide Smooth Curve (R = 1.60 m, 90 deg CCW)
    pts, x, y, h = advance_arc(x, y, h, 1.60, math.pi / 2.0)
    stroke_a.extend(pts[1:])

    # Zone 3: S-Curve Chicane (two symmetric lateral swings, R = 0.55 m)
    pts, x, y, h = advance_line(x, y, h, 0.25)
    stroke_a.extend(pts[1:])
    for sign in (1.0, -1.0):
        for step in (sign * math.pi / 3.0, -2.0 * sign * math.pi / 3.0, sign * math.pi / 3.0):
            pts, x, y, h = advance_arc(x, y, h, 0.55, step)
            stroke_a.extend(pts[1:])

    # Approach to Zone 4 corner at y = 3.05
    pts, x, y, h = advance_line(x, y, h, 3.05 - y)
    stroke_a.extend(pts[1:])

    # Zone 4: Sharp 90-deg Turn (tight R = 0.15 m corner)
    pts, x, y, h = advance_arc(x, y, h, 0.15, math.pi / 2.0)
    stroke_a.extend(pts[1:])

    # Zone 5 lead-in along top straight (y = +3.20, x from 3.25 to +0.50)
    pts, x, y, h = advance_line(x, y, h, x - 0.50)
    stroke_a.extend(pts[1:])

    # Zone 5 intentional 0.22 m broken-line gap (+0.50 -> +0.28)
    x = 0.28

    # Zone 5 exit (+0.28 -> -1.90) + return leg back to (-1.90, -3.20)
    pts, x, y, h = advance_line(x, y, h, x - (-1.90))
    stroke_b.extend(pts)
    pts, x, y, h = advance_arc(x, y, h, 0.60, math.pi / 2.0)
    stroke_b.extend(pts[1:])
    pts, x, y, h = advance_line(x, y, h, 5.20)
    stroke_b.extend(pts[1:])
    pts, x, y, h = advance_arc(x, y, h, 0.60, math.pi / 2.0)
    stroke_b.extend(pts[1:])

    assert math.hypot(x - (-1.90), y - (-3.20)) < 1e-4, f"Loop closure error: ({x}, {y})"
    return [stroke_a, stroke_b]


def draw_polyline_with_caps(
    draw: ImageDraw.ImageDraw, world_pts: list[tuple[float, float]], width_px: int, color: tuple[int, int, int]
) -> None:
    """Draw a smooth thick polyline with rounded endcaps and joints."""
    px_pts = [world_to_px(wx, wy) for wx, wy in world_pts]
    draw.line(px_pts, fill=color, width=width_px, joint='curve')
    radius = width_px / 2.0
    for cx, cy in (px_pts[0], px_pts[-1]):
        draw.ellipse((cx - radius, cy - radius, cx + radius, cy + radius), fill=color)


def generate_track_png(output_path: str) -> None:
    """Render the high-resolution track PNG with non-interfering inner zone annotations."""
    img = Image.new('RGB', (IMG_SIZE_PX, IMG_SIZE_PX), color=(250, 250, 250))
    draw = ImageDraw.Draw(img)

    # Faint outer boundary frame (outside track area, purely visual reference)
    border_tl = world_to_px(-4.75, 4.75)
    border_br = world_to_px(4.75, -4.75)
    draw.rectangle([border_tl, border_br], outline=(215, 222, 232), width=6)

    # Subtle 1m grid ticks in central courtyard (well away from camera look-ahead)
    for g in (-0.5, 0.5, 1.5):
        p0 = world_to_px(g, -1.5)
        p1 = world_to_px(g, 1.5)
        draw.line([p0, p1], fill=(238, 242, 247), width=3)
    for g in (-1.0, 0.0, 1.0):
        q0 = world_to_px(-1.0, g)
        q1 = world_to_px(2.0, g)
        draw.line([q0, q1], fill=(238, 242, 247), width=3)

    # Draw the crisp 5.5 cm black track line
    line_px = max(1, int(round((LINE_WIDTH_M / BOARD_SIZE_M) * IMG_SIZE_PX)))
    for stroke in build_circuit_strokes():
        draw_polyline_with_caps(draw, stroke, line_px, color=(15, 15, 18))

    # Draw subtle slate-blue start/finish tick marks well outside camera lateral FOV
    for side in (-1.0, 1.0):
        t0 = world_to_px(-1.30, -3.20 + side * 0.34)
        t1 = world_to_px(-1.30, -3.20 + side * 0.50)
        draw.line([t0, t1], fill=(100, 140, 200), width=8)

    # Place zone annotations well inside the courtyard / outer margin (> 0.9 m from path)
    try:
        font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 52)
        sub_font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 38)
    except OSError:
        font = ImageFont.load_default()
        sub_font = font

    label_color = (95, 130, 175)
    labels = [
        (-1.30, -3.88, 'START (+X)'),
        (0.05, -2.25, 'ZONE 1: STRAIGHTAWAY'),
        (1.85, -1.75, 'ZONE 2: WIDE CURVE'),
        (1.65, 0.55, 'ZONE 3: S-CHICANE'),
        (2.30, 2.55, 'ZONE 4: 90-DEG TURN'),
        (0.39, 2.45, 'ZONE 5: LINE GAP'),
    ]
    for lx, ly, text in labels:
        px, py = world_to_px(lx, ly)
        draw.text((px, py), text, fill=label_color, font=sub_font, anchor='mm')

    title_px = world_to_px(0.45, 0.15)
    draw.text(title_px, '5-ZONE DIAGNOSTIC CIRCUIT', fill=(120, 148, 185), font=font, anchor='mm')

    os.makedirs(os.path.dirname(output_path), exist_ok=True)
    img.save(output_path, format='PNG')
    print(f'Generated {output_path} ({IMG_SIZE_PX}x{IMG_SIZE_PX}, line_width={line_px}px)')


def main() -> None:
    parser = argparse.ArgumentParser(description='Generate Gazebo diagnostic track texture PNG.')
    parser.add_argument(
        '--output',
        default='models/diagnostic_track/materials/textures/diagnostic_track.png',
        help='Output PNG path.',
    )
    args = parser.parse_args()
    generate_track_png(args.output)


if __name__ == '__main__':
    main()
