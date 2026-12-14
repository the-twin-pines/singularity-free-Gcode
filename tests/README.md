# Independent checks and intentional refusals

`check.c` independently implements scalar position, direction and full-frame
equations, using no production rotation helpers. It compares both machines and
Jacobian translation columns, checks full/task rank separately, and checks the
pinned LinuxCNC head equations under an explicit B/Z convention conversion.

Path regressions cover signed-tilt pole crossing, disconnected regular branches,
rotary winding, active limits, redundant carriage families, true twelve-joint
full-map rank loss, near-singular numerical conditioning, look-ahead versus a
greedy dead end, an asymmetric housing collision, an interior swept collision,
unreachable poses, source identifiers, bad units, NaN and invalid directions.
An additional fixed-obstruction case is unreachable for head5 but feasible for
the same relative toolpath with hybrid12's moving workpiece and secondary carriage.

The independent replay checks freshly emitted and retained XYZBC programs for
both example paths. It reads the initial joint declaration and each printed
motion, checks block number and source object, operation and role, and
reconstructs tip and direction with scalar equations. It samples 63 interior
points of each decoded joint line against the nominal position and direction
corridor. It derives block time from the printed inverse-time word and checks
the source duration and reference quintic derivative limits in native axis units.

Both diagnostic baselines reach the same endpoint poses. Their retained
commented motions exceed the corridor at N3640 and N4030 for the tee fitting and
N210 for the twisted-surface fixture. The corresponding continuous programs pass
these checks. Three additional controls change the initial position, source
operation, or inverse-time feed while preserving the other fields.

These checks establish sampled consistency of the printed programs under the
defined model. The production interval certificate covers points between the
samples and modeled clearance. Controller runtime remains unqualified.

One child-process regression deliberately sends an unreachable pose to the real
CLI. Its `FAIL code=2` diagnostic is expected: the test requires that exit code
and verifies the old output file remains intact. The final `PASS ... checks,
0 failures` is the suite result. A passing negative case is not machining failure
silently promoted to success.

The algebraic executable checks a nonzero nilpotent, fold root decisions and
annulus-area exponents. It is separate from production kinematics.
