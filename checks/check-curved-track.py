"""Independently check the R–L example's geometry and output provenance."""

import csv
import io
import math
import re
import shutil
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory


CURVED = Path(__file__).resolve().parents[1] / "examples/train-track/curved"
TRACK = "track.curve"
FILES = ("curved-track.ps", "curved-track-pen.gcode", "source-map.tsv")
TOLERANCE = 0.000002


def require(condition, message):
    if not condition:
        raise ValueError(message)


def point_near(actual, expected, message):
    require(math.dist(actual, expected) <= TOLERANCE, f"{message}: {actual} != {expected}")


def direction(angle):
    radians = math.radians(angle)
    return math.cos(radians), math.sin(radians)


def polar(center, radius, angle):
    x, y = direction(angle)
    return center[0] + radius * x, center[1] + radius * y


def angle_near(actual, expected):
    return abs(math.remainder(actual - expected, 360)) <= TOLERANCE


def expected_strokes(rotation=0, shift=(0, 0)):
    # Independent fixture coordinates derived from the 30–60–90 triangles.
    cosine, sine = direction(rotation)

    def transform(x, y):
        return cosine * x - sine * y + shift[0], sine * x + cosine * y + shift[1]

    centres = [(transform(20, 30), 90 + rotation, -60), (transform(20 + 50 * math.sqrt(3), 80), 210 + rotation, 60)]
    pieces = (TRACK + ".piece.R1", TRACK + ".piece.L1")
    for role, radii in (("left", (60, 40)), ("right", (40, 60))):
        shapes = [(center, radius, start, sweep) for radius, (center, start, sweep) in zip(radii, centres)]
        yield f"{TRACK}.rail.{role}", role, list(zip(pieces, shapes))

    for piece, (center, start, sweep) in zip(pieces, centres):
        for i, fraction in enumerate((0.25, 0.5, 0.75), 1):
            radial = start + sweep * fraction
            first, last = (35, 65) if sweep < 0 else (65, 35)
            line = (polar(center, first, radial), polar(center, last, radial))
            yield f"{piece}.sleeper.{i:02}", "sleeper", [(piece, line)]


def stroke_start(role, shape):
    return shape[0] if role == "sleeper" else polar(*shape[:3])


class Records:
    def __init__(self, program):
        self.lines = program.splitlines()
        self.position = 0

    def peek(self):
        return self.lines[self.position] if self.position < len(self.lines) else ""

    def take(self):
        require(self.position < len(self.lines), "unexpected end of program")
        self.position += 1
        return self.lines[self.position - 1]

    def exact(self, expected, message="unexpected record"):
        actual = self.take()
        require(actual == expected, f"{message} at line {self.position}: {actual}")

    def match(self, pattern, message):
        record = self.take()
        match = re.fullmatch(pattern, record)
        require(match, f"{message} at line {self.position}: {record}")
        return match.groups()

    def done(self):
        require(self.position == len(self.lines), "surplus output after program end")


DECIMAL = r"(-?\d+\.\d{6})"
POINT = f"{DECIMAL} {DECIMAL}"
XY = f"X{DECIMAL} Y{DECIMAL}"


def inspect_postscript(content, strokes):
    ps = Records(content)
    ps.exact("%!PS-Adobe-3.0 EPSF-3.0")
    bounds = tuple(map(int, ps.match(r"%%BoundingBox: (-?\d+) (-?\d+) (-?\d+) (-?\d+)", "invalid page bounding box")))
    require(bounds[0] < bounds[2] and bounds[1] < bounds[3], "empty page bounding box")
    ps.exact(f"%%Title: {TRACK}")
    ps.exact("%%Pages: 1")
    ps.exact("%%EndComments")
    ps.exact("72 25.4 div dup scale")
    ps.exact("1 setlinecap")
    ps.exact("1 setlinejoin")
    ps.exact("0.6 setlinewidth")
    ps.exact(f"% @object {TRACK}")
    owners = {}
    for stroke, role, components in strokes:
        ps.exact(f"% @source {stroke} {stroke}.pass.1")
        start = tuple(map(float, ps.match(f"newpath {POINT} moveto", "missing traversal start")))
        point_near(start, stroke_start(role, components[0][1]), "wrong start in PostScript")
        heading = None
        for piece, shape in components:
            ps.exact(f"% @piece {piece}", "PostScript primitive has no correct piece")
            if role == "sleeper":
                end = tuple(map(float, ps.match(f"{POINT} lineto", "missing sleeper line")))
                point_near(end, shape[1], "wrong sleeper endpoint in PostScript")
            else:
                x, y, radius, first, last, arc = ps.match(
                    f"{POINT} {DECIMAL} {DECIMAL} {DECIMAL} (arc|arcn)", "missing rail arc"
                )
                center, radius, first, last = (float(x), float(y)), float(radius), float(first), float(last)
                sign = -1 if arc == "arcn" else 1
                point_near(polar(center, radius, first), start, "PostScript rail gap")
                if heading is not None:
                    require(angle_near(first + sign * 90, heading), "PostScript oriented tangent mismatch")
                reference_center, reference_radius, reference_first, reference_sweep = shape
                point_near(center, reference_center, "wrong rail circle centre")
                require(abs(radius - reference_radius) <= TOLERANCE, "wrong rail radius")
                require(angle_near(first, reference_first), "wrong rail entry angle")
                require(abs((last - first) - reference_sweep) <= TOLERANCE, "wrong rail arc sweep")
                require((last - first) * sign > 0, "wrong arc direction")
                start, heading = polar(center, radius, last), last + sign * 90
            owners[stroke, piece] = ps.position
        ps.exact("stroke", "expected one completed working traversal")
    ps.exact(f"% @endobject {TRACK}")
    ps.exact("showpage")
    ps.exact("%%EOF")
    ps.done()
    return owners


def check_arc_segment(previous, current, shape, previous_angle):
    center, radius, first, sweep = shape
    dx, dy = current[0] - center[0], current[1] - center[1]
    require(abs(math.hypot(dx, dy) - radius) <= TOLERANCE, "pen endpoint is off the rail circle")
    angle = math.remainder(math.degrees(math.atan2(dy, dx)) - first, 360)
    fraction = angle / sweep
    require(previous_angle < fraction <= 1 + TOLERANCE, "pen segment reverses or crosses a piece boundary")
    x, y = previous
    chord_x, chord_y = current[0] - x, current[1] - y
    offset_x, offset_y = center[0] - x, center[1] - y
    # The radial extremum of a chord is its closest point to the centre.
    nearest = (offset_x * chord_x + offset_y * chord_y) / (chord_x**2 + chord_y**2)
    nearest = max(0, min(1, nearest))
    error = radius - math.hypot(offset_x - nearest * chord_x, offset_y - nearest * chord_y)
    require(error <= 0.04, f"pen chord error is {error:.6f} mm")
    return fraction


def inspect_pen(content, strokes, owners):
    pen = Records(content)
    pen.exact("(Offline pen illustration. Z5 means raised and Z0 means touching.)")
    pen.exact(f"(@object {TRACK})")
    for record in ("G21", "G90", "G94", "G0 Z5.000000"):
        pen.exact(record)
    rows = []
    for stroke, role, components in strokes:
        traversal = stroke + ".pass.1"
        pen.exact(f"(@source {stroke} {traversal})", "expected one named traversal")
        previous = tuple(map(float, pen.match(f"G0 {XY}", "missing raised positioning move")))
        point_near(previous, stroke_start(role, components[0][1]), "wrong pen stroke start")
        pen.exact("G1 Z0.000000 F300")
        for piece, shape in components:
            pen.exact(f"(@piece {piece})", "unowned working segment or incorrect piece")
            point_near(previous, stroke_start(role, shape), "pen rail gap")
            fraction = 0
            moves = 0
            while pen.peek().startswith(("G0 X", "G1 X")):
                current = tuple(map(float, pen.match(f"G1 {XY} F600", "pen-down travel or invalid work move")))
                if role == "sleeper":
                    point_near(current, shape[1], "wrong pen sleeper endpoint")
                else:
                    fraction = check_arc_segment(previous, current, shape, fraction)
                moves += 1
                rows.append((str(pen.position), str(owners[stroke, piece]), TRACK, piece, stroke, role, traversal))
                previous = current
            if role == "sleeper":
                require(moves == 1, "sleeper must have exactly one working move")
            else:
                require(moves > 1 and abs(fraction - 1) <= TOLERANCE, "rail arc must finish through subdivided moves")
                point_near(previous, polar(shape[0], shape[1], shape[2] + shape[3]), "pen arc ends early")
        pen.exact("G0 Z5.000000", "expected a single lift after continuous traversal")
    pen.exact(f"(@endobject {TRACK})")
    pen.exact("G0 X0.000000 Y0.000000")
    pen.exact("M2")
    pen.done()
    return rows


def check_programs(postscript, pen, source_map, rotation=0, shift=(0, 0)):
    strokes = list(expected_strokes(rotation, shift))
    owners = inspect_postscript(postscript, strokes)
    expected = inspect_pen(pen, strokes, owners)
    rows = list(csv.reader(io.StringIO(source_map), delimiter="\t"))
    require(rows and rows[0] == ["pen_line", "postscript_line", "track", "piece", "stroke", "role", "traversal"],
            "source map header differs")
    require(rows[1:] == list(map(list, expected)), "source map does not match actual working lines")
    require(len(expected) == 60, "expected 60 working pen moves")


def negative_programs(ps, pen, source_map):
    # Hold the first point of the left-hand piece's rail fixed while changing
    # its direction. The native PostScript arc could otherwise hide a gap
    # with an implicit lineto or appear connected with a kink.
    start = polar((20 + 50 * math.sqrt(3), 80), 40, 210)
    cos, sin = direction(211)
    bent_center = (start[0] - 40 * cos, start[1] - 40 * sin)
    original = "106.602540 80.000000 40.000000 -150.000000 -90.000000 arc"
    changed = f"{bent_center[0]:.6f} {bent_center[1]:.6f} 40.000000 -149.000000 -90.000000 arc"
    first_chord = next(line for line in pen.splitlines() if line.startswith("G1 X"))
    cases = [
        ("PostScript rail gap", ps.replace(original, original.replace("-150.000000", "-149.000000")), pen, source_map),
        ("oriented tangent mismatch", ps.replace(original, changed), pen, source_map),
        ("pen-down travel", ps, pen.replace("G1 X", "G0 X", 1), source_map),
        ("unowned working segment", ps, pen.replace("(@piece track.curve.piece.R1)\n", "", 1), source_map),
        ("pen chord error", ps, pen.replace(first_chord + "\n", "", 1), source_map),
        ("source map does not match", ps, pen, source_map.replace("track.curve.piece.R1", "track.curve.piece.L1", 1)),
    ]
    for message, *program in cases:
        try:
            check_programs(*program)
        except ValueError as error:
            require(message in str(error), f"negative case failed for wrong reason: {error}")
        else:
            raise ValueError(f"accepted invalid program: {message}")


def emit(out, rotation=0, shift=(0, 0)):
    subprocess.run([
        sys.executable, str(CURVED / "draw.py"), "--out", str(out),
        "--rotate-deg", str(rotation), "--translate-mm", *map(str, shift),
    ], check=True)
    return [(out / name).read_text(encoding="ascii") for name in FILES]


def main():
    checked_files = [(CURVED / name).read_text(encoding="ascii") for name in FILES]
    with TemporaryDirectory() as directory:
        out = Path(directory)
        require(emit(out) == checked_files, "curved outputs need regeneration from track.ini")
        check_programs(*checked_files)
        rotated = emit(out, rotation=37, shift=(90, 15))
        check_programs(*rotated, rotation=37, shift=(90, 15))
        interpreter = shutil.which("gs")
        if interpreter:
            subprocess.run([
                interpreter, "-q", "-dNOPAUSE", "-dBATCH", "-sDEVICE=nullpage",
                str(CURVED / FILES[0]), str(out / FILES[0]),
            ], check=True)
            print("curved-track PostScript interpreter passed (base and transformed)")
        else:
            print("curved-track PostScript interpreter skipped (gs unavailable)")
    negative_programs(*checked_files)
    print("curved-track checks passed (8 traversals, 60 owned pen moves, 6 rejecting controls)")


if __name__ == "__main__":
    main()
