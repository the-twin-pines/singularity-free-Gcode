"""Lower the curved pen fixture to PostScript and a machine-neutral pen trace."""

import argparse
import configparser
import csv
import math
import re
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Arc:
    center: tuple[float, float]
    radius: float
    first_angle: float
    sweep: float

    def point(self, fraction):
        angle = math.radians(self.first_angle + fraction * self.sweep)
        x, y = self.center
        return x + self.radius * math.cos(angle), y + self.radius * math.sin(angle)

    def chords(self, error):
        # Reserve more than the coordinate rounding error in the pen program.
        sine = math.sqrt(min(1, (error - 1e-6) / (2 * self.radius)))
        angle_limit = min(180, math.degrees(4 * math.asin(sine)))
        count = math.ceil(abs(self.sweep) / angle_limit)
        return [self.point(segment / count) for segment in range(1, count + 1)]


def load_geometry(path, rotation, translation):
    spec = configparser.ConfigParser()
    with path.open() as file:
        spec.read_file(file)
    track = spec["track"]
    identifier = track["id"]
    if not re.fullmatch(r"track\.[a-zA-Z0-9_]+", identifier):
        raise ValueError("expected a track identifier of the form track.name")
    heading = track.getfloat("heading_deg") + rotation
    origin_x, origin_y = map(float, track["origin_mm"].split())
    cosine, sine = math.cos(math.radians(rotation)), math.sin(math.radians(rotation))
    position = (
        origin_x * cosine - origin_y * sine + translation[0],
        origin_x * sine + origin_y * cosine + translation[1],
    )
    half_gauge = track.getfloat("gauge_mm") / 2
    half_span = track.getfloat("sleeper_half_span_mm")
    error = track.getfloat("maximum_chord_error_mm")
    if not all(math.isfinite(value) for value in (*position, heading, half_span, half_gauge, error)):
        raise ValueError("track parameters must be finite")
    if not 0 < half_gauge < half_span or error <= 1e-6:
        raise ValueError("invalid gauge, sleeper span, or chord error")

    rails = {"left": [], "right": []}
    sleepers = []
    for name in spec.sections():
        if name == "track":
            continue
        if not re.fullmatch(r"piece\.[a-zA-Z0-9_]+", name):
            raise ValueError(f"invalid piece identifier: {name}")
        part = spec[name]
        piece = identifier + "." + name
        direction = {"L": 1, "R": -1}[part["turn"]]
        radius = part.getfloat("radius_mm")
        sweep_magnitude = part.getfloat("sweep_deg")
        sweep = direction * sweep_magnitude
        count = part.getint("sleepers")
        if not (
            math.isfinite(radius)
            and radius > half_span
            and 0 < sweep_magnitude < 180
            and count >= 1
        ):
            raise ValueError(f"{name}: invalid radius, sweep, or sleeper count")
        tangent = math.radians(heading)
        center = (
            position[0] - direction * radius * math.sin(tangent),
            position[1] + direction * radius * math.cos(tangent),
        )
        initial_angle = heading - direction * 90
        centreline = Arc(center, radius, initial_angle, sweep)
        for role, side in (("left", 1), ("right", -1)):
            arc = Arc(center, radius - direction * side * half_gauge, initial_angle, sweep)
            rails[role].append((piece, arc))
        for index in range(1, count + 1):
            fraction = index / (count + 1)
            x, y = centreline.point(fraction)
            angle = math.radians(heading + sweep * fraction)
            dx, dy = -half_span * math.sin(angle), half_span * math.cos(angle)
            stroke = f"{piece}.sleeper.{index:02}"
            sleepers.append((stroke, "sleeper", [(piece, ((x - dx, y - dy), (x + dx, y + dy)))]))
        position = centreline.point(1)
        heading += sweep

    if not rails["left"]:
        raise ValueError("track must have at least one piece")
    strokes = [(f"{identifier}.rail.{role}", role, pieces) for role, pieces in rails.items()]
    return identifier, error, strokes + sleepers


def number(value):
    return f"{0 if abs(value) < 0.5e-6 else value:.6f}"


def xy(point):
    return " ".join(map(number, point))


def pen_xy(point):
    x, y = map(number, point)
    return f"X{x} Y{y}"


def lower(identifier, error, strokes, output):
    ps = [
        "%!PS-Adobe-3.0 EPSF-3.0", "",
        f"%%Title: {identifier}", "%%Pages: 1", "%%EndComments",
        "72 25.4 div dup scale", "1 setlinecap", "1 setlinejoin", "0.6 setlinewidth",
        f"% @object {identifier}",
    ]
    pen = [
        "(Offline pen illustration. Z5 means raised and Z0 means touching.)",
        f"(@object {identifier})", "G21", "G90", "G94", "G0 Z5.000000",
    ]
    source_map = []
    points = []
    for stroke, role, components in strokes:
        traversal = stroke + ".pass.1"
        first = components[0][1]
        start = first.point(0) if isinstance(first, Arc) else first[0]
        ps.extend((f"% @source {stroke} {traversal}", f"newpath {xy(start)} moveto"))
        pen.extend((f"(@source {stroke} {traversal})", f"G0 {pen_xy(start)}", "G1 Z0.000000 F300"))
        points.append(start)

        for piece, shape in components:
            ps.append(f"% @piece {piece}")
            pen.append(f"(@piece {piece})")
            if isinstance(shape, Arc):
                end_angle = shape.first_angle + shape.sweep
                operation = "arc" if shape.sweep > 0 else "arcn"
                ps.append(
                    f"{xy(shape.center)} {number(shape.radius)} "
                    f"{number(shape.first_angle)} {number(end_angle)} {operation}"
                )
                endpoints = shape.chords(error)
            else:
                endpoints = [shape[1]]
                ps.append(f"{xy(shape[1])} lineto")
            for endpoint in endpoints:
                pen.append(f"G1 {pen_xy(endpoint)} F600")
                source_map.append((len(pen), len(ps), identifier, piece, stroke, role, traversal))
            points.extend(endpoints)

        pen.append("G0 Z5.000000")
        ps.append("stroke")

    x, y = zip(*points)
    # The analytic curve can extend beyond its sampled points by at most the
    # chord error. Allow also for the 0.6 mm stroke and rounding.
    margin = error + 0.301
    points_per_mm = 72 / 25.4
    bounds = (
        math.floor((min(x) - margin) * points_per_mm),
        math.floor((min(y) - margin) * points_per_mm),
        math.ceil((max(x) + margin) * points_per_mm),
        math.ceil((max(y) + margin) * points_per_mm),
    )
    ps[1] = "%%BoundingBox: " + " ".join(map(str, bounds))
    ps.extend((f"% @endobject {identifier}", "showpage", "%%EOF"))
    pen.extend((f"(@endobject {identifier})", "G0 X0.000000 Y0.000000", "M2"))
    for filename, lines in (("curved-track.ps", ps), ("curved-track-pen.gcode", pen)):
        (output / filename).write_text("\n".join(lines) + "\n", encoding="ascii")
    with (output / "source-map.tsv").open("w", encoding="ascii", newline="") as file:
        writer = csv.writer(file, delimiter="\t", lineterminator="\n")
        writer.writerow(("pen_line", "postscript_line", "track", "piece", "stroke", "role", "traversal"))
        writer.writerows(source_map)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=Path(__file__).with_name("track.ini"))
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--rotate-deg", type=float, default=0)
    parser.add_argument("--translate-mm", type=float, nargs=2, default=(0, 0))
    args = parser.parse_args()
    result = load_geometry(args.input, args.rotate_deg, args.translate_mm)
    args.out.mkdir(parents=True, exist_ok=True)
    lower(*result, args.out)


if __name__ == "__main__":
    main()
