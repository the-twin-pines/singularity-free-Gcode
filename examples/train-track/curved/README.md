# A right turn followed by a left turn

Two circular pieces form a single track with two continuous rails. Piece R1 turns
right. At its exit, piece L1 turns left from the same position and heading. The
left rail stays left of the directed centreline on both pieces. Its radius changes
from 60 mm to 40 mm at the join. The right rail changes from 40 mm to 60 mm.

The running example credits Danny Calegari’s
[Laying train tracks](https://lamington.wordpress.com/2011/12/02/laying-train-tracks/).
The R/L piece sequence follows the article’s idea of each piece establishing the
entry pose of the next. The 60° turns, 50 mm centreline radius and 20 mm gauge in
this fixture are illustrative choices. The generated drawing comes from the
geometry in [track.ini](track.ini). The historical source catalog and rights map
are maintained at
[dilapidated-shed/casselman](https://github.com/dilapidated-shed/casselman/blob/79b155f4a4f37826b49c7ecbeb494bda6add41d4/provenance/RIGHTS.md).

## Expected geometry

| Location | Centreline in mm | Oriented tangent |
|---|---|---|
| R1 entry | (20, 80) | (1, 0) |
| R1 exit and L1 entry | (20 + 25√3, 55) | (½, −√3/2) |
| L1 exit | (20 + 50√3, 30) | (1, 0) |

The track uses a right-handed plane with positive angles turning
counterclockwise. Both rails meet across the joint with the shared tangent.
Three 30 mm sleepers per piece cross the rails along normals at ¼, ½ and ¾ of
the sweep. A whole-track rotation acts about the origin before translation.

## Drawing and source associations

- [curved-track.ps](curved-track.ps) uses two exact circular arc operators on each
  rail path and one line per sleeper.
- [curved-track-pen.gcode](curved-track-pen.gcode) uses one pen-down traversal per
  rail, crossing the join without lifting. Each rail has 27 working XY segments.
  Along each chord, the radial distance to the ideal circle is at most
  0.04 mm, including output rounding. The six sleepers use one working move each.
- [source-map.tsv](source-map.tsv) indexes all 60 working XY segments by 1-based
  line number in both outputs. For example, the row for pen line 27 identifies the
  L1 piece, the continuous left rail and that rail’s single pass. To find the
  entire traversal, select rows with traversal ID `track.curve.rail.left.pass.1`.

The pen trace represents only abstract planar motion, with Z5 raised and Z0 touching.

Regenerate the three files from the repository root using
`python3 examples/train-track/curved/draw.py --out examples/train-track/curved`.
To draw a transformed copy in a separate output directory, add
`--rotate-deg 37 --translate-mm 90 15` and supply the alternate `--out` path.

Run the existing `sh checks/check-train-track.sh`. It checks the straight example,
then independently parses both curved outputs and their source map, checks the
base and transformed geometry, and tests that a gap, tangent kink, pen-down
rapid move, missing owner, excessive chord error and incorrect source map each fail. Ghostscript
executes both curved pages when available.
