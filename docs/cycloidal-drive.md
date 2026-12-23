# Cycloidal drive

[`cycloidal_drive.fs`](../cycloidal_drive.fs) is a complete, independent Feature Studio. It creates one or two cycloid discs, a one-piece eccentric shaft, the ring pins and the output pins, all in mesh. Edit it directly at the repository root. The gear build leaves it untouched.

Onshape successfully added the corrected FeatureScript 3132 feature to a test Part Studio. Check engagement separately when increasing clearance. See [validation](#validation).

## Install

1. Create a new **Feature Studio**, replace its contents with `cycloidal_drive.fs` and click **Commit**.
2. In a Part Studio, open **Add custom features** and add **Cycloidal drive**.
3. Accept the defaults first. They give a 20:1 drive with a 62 mm ring pin circle. Then change **Input angle** to watch it turn.

The feature does not make the housing, output flanges or bearings. Use the pin positions and the variables below to model them.

## Parameters

| Parameter | Default | How to choose it |
|---|---:|---|
| **Ratio (disc lobes)** | 20 | Input turns per output turn. The ring gets one more pin. Output turns backward. |
| **Ring pin circle diameter** | 62 mm | Sets the overall size. |
| **Ring pin diameter** | 5 mm | The diameter that touches the disc. Enter the roller or bushing OD if fitted. |
| **Eccentricity** or **Coefficient K1** | 1 mm / 0.65 | K1 = eccentricity × ring pins ÷ pin circle radius. Start at 0.5 to 0.75. |
| **Number of discs** | 2 | Two discs on opposite eccentrics cancel the main imbalance. A small rocking couple remains. |
| **Disc thickness**, **Gap between discs** | 13, 0.5 mm | Choose thickness for the bearing width. The gap stays visible and has no effect with one disc. |
| **Disc bore diameter** | 24 mm | Eccentric bearing OD plus any fit allowance. |
| **Number of output pins** | 8 | The builds reviewed use 5 to 12. |
| **Output pin circle diameter** | 40 mm | Larger lowers pin load and free play, until the holes near the lobes. |
| **Output pin diameter** | 8 mm | The diameter that touches the disc. |
| **Pin circle reduction** | 0.03 mm | Allowance for pin, bore and eccentric position errors. |
| **Profile offset** | 0 mm | Even inward offset for print growth, coating or oversize pins. |
| **Output hole clearance (radial)** | 0.05 mm | Hole diameter = pin diameter + 2 × eccentricity + 2 × clearance. |
| **Eccentric diameter** | 18 mm | Eccentric bearing ID. |
| **Shaft diameter** | 15 mm | Must be below eccentric diameter − 2 × eccentricity, or the bearing cannot slide on. |
| **Shaft bore diameter** | 0 mm | Through bore for a motor shaft. 0 is solid. |
| **Extension below / above discs** | 10, 10 mm | Shaft length outside the stack. |
| **Ring / output pin overhang** | 4, 4 mm | Pin length beyond the stack at each end. |
| **Rollers on pins** | off | Splits each pin into a core and a separate roller. Enter both core diameters. |
| **Input angle** | 0° | Turns the mechanism for checking. |
| **Location**, **Variable prefix** | origin, `cycloid` | The connector Z axis is the input axis. The lower face of disc 1 sits at Z = 0. |

The feature reports K1, a conservative lower bound for the disc wall, the swept diameter, estimated free play and how to mount disc 2. The K1 input uses the installed pin circle radius `R`. The reported K1 and undercut calculation use the reduced generating radius `r`, so a nonzero reduction makes the reported value higher.

**Check engagement.** Keep pin circle reduction plus profile offset below twice the eccentricity. Otherwise the disc’s maximum reach `r + 2e − q` cannot exceed the innermost ring radius `R − p`. The feature currently accepts this condition. With the defaults and a 2.1 mm profile offset, the maximum reach is 28.37 mm and the pins start at 28.50 mm. The disc cannot drive against them. Passing this check alone does not guarantee useful contact.

It writes `#<prefix>Ratio`, `RingPins`, `Eccentricity`, `K1`, `OutputHoleDiameter`, `SweepDiameter`, `MinimumWall` and `FreePlay`. If the ring pins sit in a cylindrical housing, keep the bore between pins larger than `SweepDiameter`.

## Starting points

Values marked * are choices made here to complete the design. The others come from the linked build.

| | Printed, 15:1 | Machined, 19:1 | Machined, 39:1 |
|---|---:|---:|---:|
| Source | [HowToMechatronics](https://howtomechatronics.com/how-it-works/what-is-cycloidal-driver-designing-3d-printing-and-testing/) | [HowToMechatronics](https://howtomechatronics.com/projects/cnc-machined-vs-3d-printed-cycloidal-drive-designing-testing/) | [UW Robotics](https://uwaterloo.atlassian.net/wiki/spaces/UWRT/pages/33962263427/Cycloidal+Drive+-+Rev+1+Prototype+Journal) |
| Ring pin circle / pin diameter | 90 / 13 mm | 66 / 8 mm | 100 / 5 mm |
| Eccentricity (K1) | 1.5 mm (0.53) | 1 mm (0.61) | 0.8 mm (0.64) |
| Output pins | 6* × 13 mm | 6 × 8 mm | 12 × 5 mm |
| Output pin circle | 52 mm* | 41 mm* | 65 mm |
| Disc bore / eccentric diameter | 24* / 15* mm | 26 / 17 mm | 37.02 / 30 mm |
| Shaft diameter | 10 mm* | 12 mm* | 25 mm* |
| Pin core diameter | 6 mm | 6 mm | none |
| Pin circle reduction | 0* | 0.03 mm* | 0.03 mm* |
| Profile offset | 0.1 to 0.2 mm* | 0* | 0* |
| Output hole clearance | 0.1 to 0.2 mm* | 0.05 mm* | 0.05 mm* |

The clearances are first guesses. Print or cut a test piece, measure it and adjust. The 19:1 build used no profile clearance, and its coated discs had to be sanded before they fitted.

## Geometry

With ring radius `R`, pin radius `p`, eccentricity `e`, `z` lobes and `n = z + 1` ring pins, use `r = R − pin circle reduction` and `q = p + profile offset`. In the disc frame the pin centers follow

`B(t) = r (cos t, sin t) − e (cos nt, sin nt)`

The disc edge is `B` moved inward by `q` along its normal. At input angle `φ` the disc center is at `e (cos φ, sin φ)` and the disc has turned by `−φ/z`. Each lobe is one cubic spline from valley to valley with exact end tangents. The point count doubles from 32 until the estimated error is small enough. If 256 points do not suffice, the lobe is too close to a cusp and the feature stops.

**Undercut.** The pin radius must stay below the smallest convex radius of `B`. With `K1 = n e / r`:

- `K1 ≤ (n − 2)/(2n − 1)`: `r (1 + K1)² / (1 + n K1)`, at the lobe tip.
- Otherwise: `r √(27 z (1 − K1²) / (n + 1)³)`, on the lobe shoulder.

**Free play.** With the input locked and perfect parts, the feature estimates the total output play in radians as

`2 (offset + reduction √(1 − K1²)) / (e z) + 2 × hole clearance / output pin circle radius`

The estimate ignores the angular position of the individual pins. Check multiple input angles and measure lost motion under a specified reversing torque. Bearing clearance, tolerances and deflection also affect the measurement.

**Identical discs.** Disc 2 needs its lobes shifted half a pitch relative to its holes. If `2 z j / holes` is an odd integer for some whole `j`, turning disc 1 by `j` hole pitches does this. Otherwise the feature offsets the holes by a quarter lobe pitch, and disc 2 is disc 1 flipped over. Either way you make one part twice.

## Cross-check of the sources

| Topic | Result |
|---|---|
| Disc profile | [Shin and Kwon 2006](https://doi.org/10.1016/j.mechmachtheory.2005.08.001) Eqs. 12–13, [Sensinger 2010](https://doi.org/10.1115/1.4000832) Eqs. 2–3 and the normal offset in [Applied Mechanics §10.9](https://mechanics.ju.se/MachineElements/cycloidal-strainwave.html) agree within 1e-12 mm on eight designs. |
| Meaning of the angle | Sensinger calls the profile angle the input angle. It is the disc angle, as in Shin and Kwon. One lobe spans `2π/z`. |
| Undercut limit | Sensinger Eq. 4 is exact only above the K1 threshold given earlier. Below it the formula rejects some valid pins, by about 25% of the limit at K1 = 0.2 with 40 or more lobes. |
| Largest eccentricity | `e < R/n` prevents a cusp but does not prevent undercut. "Less than half the roller diameter" is a rule of thumb. It is not a geometric limit. |
| Output holes | Hole **diameter** = pin diameter + 2e. Sources that say "larger by the eccentricity" mean the radius. |
| Backlash | Sensinger Eq. 9 matches contact simulation for a profile offset. A pin circle reduction gives less play, by `√(1 − K1²)`. |
| Second disc | "Needs an odd number of lobes" applies only to a 180° turn. Other hole counts or flipping the disc remove the limit. |
| K1 range | Recommendations are 0.48 to 0.74 for 13 to 23 lobes and 0.65 to 0.9 for 25 to 59 (Applied Mechanics §10.9), and 0.4 to 0.7 in [US 5431605](https://patents.google.com/patent/US5431605A/en) for a related roller drive. The feature warns outside 0.4 to 0.9. |

## Validation

Run `PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s python -p test_cycloidal_drive.py -v`. The tests evaluate the math helpers from the `.fs` file itself.

- **Numerical checks:** passed. They cover the profile, tangents, undercut limit, running clearance through a turn, disc indexing, free play and spline density.
- **Local source checks:** passed. The whole feature was also run once through a mock geometry layer for eight designs at six input angles. Ring gaps, hole gaps, eccentrics and both discs matched the predictions, and the largest spline error over 147 random designs was 0.41 µm. That harness is not in the repository and is not a FeatureScript compiler.

### Live Onshape checks

On 2026-12-23 the original dialog failed precondition analysis at line 383. [Onshape conditional visibility](https://cad.onshape.com/FsDoc/uispec.html#conditional-visibility) permits comparisons on booleans and enums. The original dialog compared the integer disc count to 2. With the 3132 header and import, MCP `test_feature` evaluated the function successfully even though `create_geometry` failed to add it. Include a Part Studio insertion test after dialog changes.

With the gap field always visible, `create_geometry` found the corrected 3132 feature specification, added the default feature to a temporary Part Studio and returned rendered views. Diagnostic runs confirmed 32 solids and a 26.5 mm stack with two discs, and 31 solids and a 13 mm stack with one disc even with a 37 mm gap setting. Both cases had zero sheets and zero disc collisions.

Earlier geometry tests used MCP `test_feature` on the original 3095 code from `596c412` with temporary diagnostics to count bodies and measure distances. Each case below left zero sheets. Neither disc collided with any other solid in its nominal pose.

| Test case | Solids | Observation |
|---|---:|---|
| Defaults at 0°, 17° and 90° | 32 each | Two discs, one shaft, 21 ring pins and eight output pins. Across both discs and all three angles the minimum ring gaps ranged from 0.02206 to 0.02212 mm. Output pin gaps were 0.050 mm. |
| Single disc | 31 | Minimum shaft gap of 3 mm |
| 11 lobes, five output pins, 17° input | 20 | Flipped-disc configuration with 0.050 mm output pin gaps |
| Rollers and Ø8 mm shaft bore | 61 | Includes 29 separate rollers |
| Ø8 mm shaft bore, connector at (12, 34, 56) mm with local Z along world X | 32 | Disc 1 extended from X = 12 to 25 mm. Measured shaft bore radius was 4 mm. |

Two additional tests deliberately changed the relative angles in temporary copies of the feature.

- With the discs held in their nominal poses, advancing only the output pins by 0.15° caused collisions at 0° input. At 21.4286° input the same advance left a 0.00141 mm gap. This checks the angle dependence of the hole clearance alone.
- With a 2.1 mm profile offset, the original phase gave a ring gap over 2 mm. Rotating the lobe profile by half a pitch to align a tip with the nearest ring pin on disc 1 left 0.130 mm, confirming the reach calculation above.

These runs sampled static poses. Interactive dialog edits, a continuous motion sweep in Onshape and physical assembly remain unverified.

The feature does not calculate strength, bearing life, contact stress or efficiency.
