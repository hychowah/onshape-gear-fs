# Gear workbench technical reference

For installation and a first gear, see the [project README](../README.md).
Run the commands below from the repository root.

- [Edit and export the FeatureScript](#edit-and-export-the-featurescript)
- [How to place a mesh](#how-to-place-a-mesh)
- [Bearing wave spring](#bearing-wave-spring)
- [Gear end chamfers](#gear-end-chamfers)
- [Straight spur tooth runout](#straight-spur-tooth-runout)
- [Straight bevel geometry](#straight-bevel-geometry)
- [Planetary tooth roots and contact](#planetary-tooth-roots-and-contact)
- [Worm-wheel generation](#worm-wheel-generation)
- [Matching an existing worm](#matching-an-existing-worm)
- [Construction by gear family](#construction-by-gear-family)
- [Worm set performance](#worm-set-performance)
- [Check the profiles](#check-the-profiles)

The standalone [cycloidal drive](cycloidal-drive.md#validation) has separate Onshape test results and clearance limits. It is independent of the `gear.fs` export.

## Feature Studio version

If Onshape rejects the version header when pasting the export, keep the new Feature Studio’s version declaration and standard-library import, then paste the contents of `gear.fs` below its import. Verify compilation in that studio.

## Edit and export the FeatureScript

Edit the files in `featurescript/`. For example, `planetary.fs` builds the planetary set, `spur_profile.fs` generates shared tooth profiles, and `gear_feature.fs` defines the main Gear dialog and dispatcher. The worm set spans `worm.fs`, `wheel_envelope.fs`, `wheel_cutter.fs`, and `worm_set.fs`. Search these source files for a function name from an Onshape error stack.

From the repository root, rebuild the tracked export and verify it with Python 3:

```sh
python3 tools/build_featurescript.py
python3 tools/build_featurescript.py --check
```

Paste the resulting `gear.fs` into one Feature Studio. Commit it alongside its source changes. When adding a fragment, list its filename once in `featurescript/order.txt`, which determines assembly order. The check exits unsuccessfully if a fragment is missing, duplicated or unlisted, or the export is stale.

## How to place a mesh

In **Gear** and **Planetary gear**, **Offset distance** moves the entire feature along the selected **Location** connector’s Z axis. With no connector selected, the distance is measured from the world origin along world Z. The default is 0 mm. Negative values move toward −Z. All members and their mate connectors move together, preserving center distances and tooth geometry.

**Opposite direction** leaves the offset fixed. For example, a 5 mm spur gear with a +3 mm offset starts at local Z = 3 mm and ends at 8 mm, or at −2 mm with **Opposite direction** enabled. The shifted origin defines the location end for chamfers and runout, and the apex for a bevel set.

Live Onshape placement checks used a test wrapper around the exported features. A 20-tooth, module 1 mm spur gear with a 5 mm face, 4 mm axle hole setting and 20 mating teeth produced one solid at each offset. The world-origin case spanned Z = 0 to 5 mm. On a rotated connector, +5 mm gave local Z = 5 to 10 mm and −5 mm with direction reversed gave −10 to −5 mm. Both mates followed the start plane and remained 20 mm apart. At +3 mm on that connector, both planetary entry points, an external double helix, a reversed internal helix and a helical rack and pinion also passed solid count, axial extent and mate position checks. These tests invoked the features programmatically. Dialog interaction and updates to existing Part Studios remain unverified.

Each gear gets a mate connector on its axis. Z is the gear axis. X runs through the middle of a tooth (through a tooth space on an internal gear).

Set **Mating teeth** on an external or internal involute gear. The feature writes `#<prefix>CenterDistance` and adds a second mate connector at the mate's center. Select that connector as the next gear’s **Location** to set the center distance. The connector preserves the first gear’s axis directions. For two identical 20-tooth external spur gears, rotate the second gear by half a tooth pitch (9°) about its own axis so a tooth faces a gap.

Change **Variable prefix** when a Part Studio has more than one gear, so the variables do not overwrite each other. The variables are `<prefix>PitchDiameter`, `<prefix>TipDiameter`, `<prefix>RootDiameter`, and `<prefix>CenterDistance`.

## Bearing wave spring

[`wave_spring.fs`](../wave_spring.fs) is a complete, independent Feature Studio. Edit it directly at the repository root. The gear build leaves it untouched.

The spring is a closed single-turn washer. The connector origin lies on the lower seating plane, with a trough along local +X. With no connector the feature uses the world frame. The outside diameter must exceed the inside diameter. ID must be at least five times the strip thickness to leave room for the normal offsets near the tightest bends.

Free height `H` and material thickness `t` are independent inputs with `H > t`. The nominal middle surface follows `z = H/2 − A cos(3θ)`, where `A = (H − t)/2`. Symmetric normal offsets of `t/2` put the lowest and highest points at local Z = 0 and Z = H. At the untrimmed inner radius `r = ID/2 − 0.2t`, the feature requires `4r² > 1.01 × 9(H − t)t` to keep the estimated crest bend radius above the offset distance with a 1% margin. It reports tight bends without changing the requested dimensions.

A periodic cubic B-spline uses 96 angular spans and straight radial rulings. The control amplitudes compensate for cubic averaging at the knots. The local test samples the height error against a limit of `0.000004 A` and checks that the edges extend beyond both trim circles. An annulus from local Z = −t to Z = H + t trims both cylindrical diameters. This geometry does not predict spring rate, preload or installed height.

Live Onshape tests invoked the standalone feature programmatically. At 20 mm ID and 26 mm OD, the (free height, thickness) pairs in mm were (0.9, 0.3), (2, 0.3), (2, 0.5) and (0.6, 0.5). A fifth case used 5 mm ID, 9 mm OD, 3 mm height and 1 mm thickness. The first ran at the origin and the rest on a translated, rotated connector. Each produced one solid with the requested cylindrical diameters and local Z range from zero to H. Mid-width thickness checks at 0°, 30°, 60°, 90° and 120° passed within 0.000001 mm. Toolbar interaction and migration of previously created springs remain untested.

## What differs from the FreeCAD workbench

- Straight bevels use a developed back-cone involute approximation. FCGear uses a spherical involute. **Bevel set** builds the pair on one apex. The apex is at the location origin shifted by **Offset distance** along Z. The pinion axis follows Z and the gear axis swings toward X by the shaft angle. At 90 degrees the pinion pitch angle is atan(pinion teeth / gear teeth). The two pitch angles add up to the shaft angle. A pinion tooth meets a gear space. Variables: `<prefix>PinionPitchDiameter`, `<prefix>GearPitchDiameter`, `<prefix>PinionPitchAngle`, `<prefix>GearPitchAngle`, `<prefix>ConeDistance`, `<prefix>ShaftAngle`.
- General edge fillets from the FreeCAD workbench are omitted. The straight spur tooth root can instead follow the cutter geometry described below.
- There is no separate gear-connector solid. Use the mate connectors.
- Timing profiles are GT2, GT3, GT5, GT8, HTD3, HTD5, and HTD8. The trapezoidal timing tool is not included; that FreeCAD command fits the fillet numerically.
- An internal involute's addendum coefficient defaults to 0. The FreeCAD internal gear defaults to about -0.4. Set **Addendum coefficient** to `-0.4` to match it.
- Straight external involutes with runout disabled, internal involutes, spur rack-and-pinion pinions, and planetary sun/planets/ring use smooth equation-derived sketches followed by one native extrusion. Each working flank is a single `skFitSpline` entity with explicit interpolation parameters and endpoint derivatives, using the merged C2 curve definitions shared with helicals. Adaptive subdivisions control numerical accuracy only; they no longer become separate sketch edges and extruded faces. Tip and root lands remain exact sketch arcs. The reference curve tolerance is `min(0.0005 mm, module * 0.0005)`, independent of **Points per flank**. Seven interior checks per interval use half that tolerance as the acceptance threshold; dense numerical tests check points between those samples. This is a spline approximation of the involute, not an exact polynomial representation. `python/test_spur_entities.py` checks the one-entity-per-flank construction, interpolation inputs and shared spur/helical wiring; Onshape's sketch fit and resulting face topology still require live regeneration.
- New straight external gears start with **Tooth root → Generate root from rack cutter** enabled and **Cutter tip radius coefficient** set to 0.38. The coefficient is the rack cutter’s tip radius divided by module. The gear root follows the envelope of that tip as it rolls, trimming the involute where the cutter undercuts it. Use your cutter’s actual coefficient when known. Zero models a sharp cutter tip. Clearing the checkbox selects the simplified profile with a radial transition below the base circle. The generator rejects cutter tips that consume the tip land or leave insufficient depth. [GearTeq’s spur gear help](https://camnetics.com/gearteq/FlashHelp2/GearTeqHelp-2012index/Spur_Gears.htm)
- The dialog sets the rounded default only during feature creation. Saved gears retain their stored root settings. A new straight rack-and-pinion uses the same 0.38 default for its pinion. The rack has its own straight-sided tooth profile. New helical gears and helical pinions start with the simplified root. Enabling their cutter root uses a sharp tip. Planetary gears use their own root controls.
- Helical external/internal involutes and rack-and-pinion pinions use equation-derived transverse profiles with one C2 B-spline per curved flank or land, exact endpoint tangents, and simple interior knots. Their profile tolerance is `min(0.0005 mm, module * 0.0005)`, independent of **Points per flank**. Cycloid helicals use chord-length C2 interpolation of their sampled profiles; their accuracy still depends on **Points per flank**. Side sheets follow the screw equations, are patterned around the axis, and are enclosed with two caps. The screw-motion approximation budget is 0.0005 mm. Double helices reverse at the midplane and have matching phases at both ends. Internal helicals subtract the generated tooth-space solid from a cylindrical rim.
- Hermite surface grids for worms, wheels and screw rotation are compacted before the kernel call: redundant join controls are removed and triple interior knots become double knots. This preserves the surfaces exactly while expressing C1 continuity directly, avoiding the unnecessary C0 seams in the previous representation. `python/test_native_splines.py` checks the old and compacted surfaces with independent de Boor evaluation. The helical regression case (module 1, 20 teeth, face 5 mm, pressure/helix angles 20°) is covered by `python/test_helical_smooth.py`; its total twist is 10.426979°.
- Standalone worms and the legacy worm-set option use the OpenSCAD Archimedean flanks. For module `m`, starts `s`, and pitch diameter `d`, the lead angle is `asin(m*s/d)` and the lead is `pi*d*tan(angle)`. The diameter must exceed `m*s`. The solid is built from four equation-driven B-spline side surfaces per start and two end caps. For a transverse point with radius `r(u)` and angle `theta(u)`, the side surface is `x = r(u)*cos(theta(u) + hand*2*pi*z/lead)`, `y = r(u)*sin(theta(u) + hand*2*pi*z/lead)`, with `0 <= z <= length`. Cubic Hermite control grids approximate this screw motion with a combined error budget below 0.001 mm; Z is exactly linear. This replaces the expensive polygon-section lofts and repeated solid unions. Surface count is independent of worm length; spline control count grows with the number of turns. Extremely long, fine-pitch worms are rejected before creating an oversized surface grid.
- To compare a worm with OpenSCAD `schnecke`, turn off **Standard worm tooth proportions** for a worm set and set the clearance coefficient to `1/6`, addendum coefficient to `0`, and pitch diameter to `m*s/sin(steigungswinkel)`. The studio retains its clearance default of `0.25`. The worm tip radius is `d/2 + (1 + head - clearance)*m`; changing clearance therefore changes both root and tip radii, as in OpenSCAD. Profiles are rotated so a tooth is centered on +X.
- Worm sets now use generated wheel surfaces instead of an approximate helical involute and cosmetic throat cut. See the geometry and compatibility notes below.

## Gear end chamfers

In **Gear → External involute**, enable **End chamfers**. Enter the outside chamfer size separately at the **Location end** and **Far end**. With **Axle hole** enabled, each bore opening also has its own size. The sizes are equal radial and axial setbacks at 45°. Zero leaves that rim sharp. For example, on a module 1 mm, 20-tooth gear with a 4 mm bore, set the location-end outside size to 0.25 mm and its bore size to 0.40 mm. The tooth tips recede by 0.25 mm at that face and the bore opens to 4.80 mm. Leave the far sizes at zero for a square far end.

The outside chamfer trims the tooth tips or the round shaft rim. It is a turned bevel about the axis. With runout, **Far end** means the end of the entire shaft, including any plain length. **Opposite direction** reverses the gear and its chamfers together. The option also applies to external helical and double-helical gears. Opposing outside chamfers must leave some axial land, opposing bore chamfers must leave some straight bore, and each end must retain material between the bore and outside bevels.

In **Gear → Internal involute**, **Gear → Planetary**, and the separate **Planetary gear** dialog, enable **Ring end chamfers**. Each end has an outside-rim size and an internal tooth-tip size. A 0.30 mm inner chamfer increases the tooth-tip diameter at that face by 0.60 mm. A 0.20 mm outside chamfer reduces the outside diameter there by 0.40 mm. Use zero to leave an edge sharp. These cuts apply only to the ring and are independent of the planetary ring root fillet. Saved features default to chamfers off.

An independent Open CASCADE reconstruction yielded one valid solid and the requested setbacks for a bored spur with four unequal chamfers, a gear with a single outside chamfer and no bore, a runout gear with a plain shaft, and a reversed runout gear with zero plain-shaft length. The same check confirmed the inner and outer setbacks on a 40-tooth standalone ring, a 66-tooth ring with a 0.20 mm root fillet, and a reversed 30-tooth ring at module 0.3 mm.

For live validation, regenerate a straight gear with different sizes on all four rims, then a gear with only one outside chamfer and no bore. Check a reversed runout gear, both zero and positive plain-shaft lengths, a helical gear, and a gear on an offset mate connector. Measure both radial and axial setbacks and verify one solid. Set **Mating teeth** to 20 and confirm both mate connectors have the gear as owner. For rings, verify all three dialog entries, asymmetric sizes, helical teeth, a planetary root fillet, and the location and far faces after a direction reversal. Live Onshape verification is pending.

## Straight spur tooth runout

For a shaft with teeth that fade out at one end, choose **Gear → External involute**, set **Helix angle** to 0° and enable **Tooth runout**. **Face width** is the full-depth working length from the plane through the offset origin perpendicular to local Z. **Runout length** is the additional axial distance over which the grooves become shallower. **Plain shaft length** adds a cylinder at the gear tip diameter after the last groove. Set it to 0 mm to end at the round face. **Opposite direction** reverses all three lengths together. An axle hole passes through the entire part.

For example, module 1 mm, 20 teeth, 20° pressure angle, a 5 mm face, 8 mm runout and 3 mm plain shaft give a 16 mm long part with a 22 mm shaft diameter at standard addendum and zero shift. Only the first 5 mm counts as full-depth meshing width.

The cutter uses the same involute flanks and root land as the straight gear, including the selected undercut, rack tip radius, shift and backlash. It travels axially through the working length, then withdraws radially in proportion to the square of the distance into the runout. This gives a tangent transition at the end of the working teeth. The withdrawal is sized against the entire tooth space so both edges of the root land clear the shaft. This is a geometric form-cutter model. A particular hob or milling setup may leave a different end shape.

An independent Open CASCADE reconstruction gave one valid solid with a 4 mm through-bore for the 20-tooth example and for a reversed 12-tooth gear with rounded undercut (cutter tip coefficient 0.38) and zero plain length. For live validation, regenerate those two examples in Onshape. Check one solid, an open through-bore, full-depth tooth length, the round end face and reversed direction. Set **Mating teeth** to 20 and verify both mate connectors at a nondefault location. Live Onshape verification is pending.

## Straight bevel geometry

Both **Straight bevel** and **Bevel set** measure face width along the pitch cone. At its large end, pitch radius is `r = module × teeth / 2`. For pitch angle `δ`, the outside radius is `r + module × cos(δ)` and the root radius is `r − (1 + clearance) × module × cos(δ)`. The corresponding axial offsets from the pitch point are `−module × sin(δ)` at the tip and `(1 + clearance) × module × sin(δ)` at the root. The small end scales about the shared apex by `1 − faceWidth / coneDistance`. The flat web starts inside the tooth roots. [KHK straight-bevel dimensions](https://www.khkgears.us/media/1220/cones-are-not-just-for-ice-cream.pdf)

The tooth flanks follow an involute on the developed back cone, with virtual tooth count `teeth / cos(δ)`. Each working flank is one smooth sketch spline. The cutter uses the same profile on two planes, scaled along rays from the apex. Revolved blank surfaces trim the teeth at their actual heel and toe. **Points per flank** sets the initial sample count. Fitting refines the spline against a sketch-space tolerance of `min(0.0005 mm, module × 0.0005)`. This is a straight-bevel design approximation. It does not establish manufactured contact, strength or a cutter-generated root fillet.

For a live check, use a 20/20 pair with module 1 mm, pressure angle 20°, shaft angle 90°, clearance 0.25 and face width 5 mm. Each large-end outside diameter should be 21.4142 mm. Inspect for smooth flanks and a continuous top land. Check a 20/40 pair, an oblique shaft angle, a bore, opposite direction and a placed standalone bevel. An independent Open CASCADE reconstruction produced one valid solid per member for the 20/20 and 20/40 right-angle examples with 3 mm bores. A 12 mm bore through the 20-tooth, 45° standalone example also left one valid solid. Live Onshape compilation and regeneration of the revised bevels are pending.

## Planetary tooth roots and contact

Both **Gear → Planetary** and **Planetary gear** start new sets with **Generate sun and planet roots** enabled. The sun and planet cutter tip radii each default to 0.38 times module. Adjust the two coefficients independently, enter zero for a sharp cutter, or clear the checkbox for simplified roots on both. Editing a saved set preserves its root settings. **Ring root fillet radius** sets a separate physical length on the finished ring. The default is 0 mm, including for older features that omit it. A positive value inserts two circular arcs per ring tooth space, tangent to the involute flanks and the outer root circle. It preserves the root diameter and trims the working flank and root land. A radius that consumes either is rejected. This models a specified finished radius. Predicting a shaped ring from its tool would require the shaping cutter geometry.

With a positive radius the generator checks the full planet tip land against the ring root circle and fillets through one mesh cycle. It uses the planet's actual carrier radius and final tip diameter. At each reachable radius the internal gear ratio gives the angular interval swept by the planet tip in a ring tooth space. The check bounds that interval against the filleted opening, including both tip corners and intermediate rotation. It rejects interference and reports an unresolved boundary separately. The numerical comparison uses a length tolerance of `1e-9 × module` at the ring root. This covers the planet tips in the ring-root region. The separate contact-ratio and root-region warnings still apply elsewhere on the teeth.

Each mesh gets a usable transverse contact ratio, available as `#<prefix>SunPlanetContactRatio` and `#<prefix>PlanetRingContactRatio`. Both use the actual carrier radius, the final tooth tips and the working involute limits of the modeled flanks. The feature warns when a tip travels past the mating working involute, a pair has less than one base pitch of contact, or its base circles lack a line of action at that spacing. A root-region warning identifies where to inspect clearance during rotation. Confirming interference requires checking the full tooth shapes through the mesh cycle.

For a live fillet check, use 1 mm module, 20° pressure angle, 18 sun teeth, 24 planet teeth, automatic 66-tooth ring and manual zero shifts. Enter 0.20 mm and measure the arcs at the outer ends of the internal tooth spaces. At 0.40 mm, sun shift +0.03 clears in the numerical check and +0.05 produces interference during rotation. Planet and ring shifts are zero in both examples. At 0.50 mm the opposing fillets consume the root land. Check both dialogs, a reversed or relocated set and a saved set with the radius omitted. An independent Open CASCADE reconstruction produced one valid ring solid at both 0.20 and 0.40 mm, and for a reversed 30-tooth ring at module 0.3 mm with a 0.06 mm fillet. Live Onshape regeneration is pending.

For a live contact-ratio check, use a 1 mm module, 20° pressure angle, manual zero shifts, 10 sun teeth, 10 planet teeth, automatic 30-tooth ring and two planets. With both cutter coefficients at 0.38, the numerical model gives about 0.816 for sun–planet and 1.093 for planet–ring. With a sharp sun cutter and a 0.38 planet cutter, expect approximately 0.736 and 1.093. Swap the two cutters and expect 0.736 and 1.013. In both planetary dialogs, check the initial settings, solid counts and warnings, then reopen saved simplified and custom-cutter sets to verify their profiles. Live regeneration is pending.

## Worm-wheel generation

To design a new pair, choose the **Number of teeth** on the wheel and the **Worm starts** for the desired reduction. For example, 20 teeth and one start give 20 worm revolutions per wheel revolution. Enter the **normal module** and face width. Under **Size by**, choose **Axis distance** if the shaft spacing is fixed, or **Worm pitch diameter** if the worm size is fixed. Leave **Standard worm tooth proportions** and **Curved wheel outside** on for a full-depth pair with automatic rim sizing. Use **Specify wheel rim diameter** when the design has a specific outside-diameter constraint.

The wheel is generated from the mating worm flanks, with an extended hob tip for root clearance in standard mode, using angular ratio `q = -hand*starts/teeth`. Working flanks satisfy the equation of meshing, `normal dot (worm velocity - wheel velocity) = 0`; thread-tip edge sweeps join them to the root surface. The blank truncates the top lands: by default its outside is concave across the face, with an optional cylindrical legacy blank. This follows the generating-surface envelope condition described in [NASA's gear geometry reference](https://ntrs.nasa.gov/api/citations/19970001473/downloads/19970001473.pdf).

The wheel uses the axial pitch implied by the worm lead. For lead angle `gamma`, its reference pitch diameter is `module*teeth/cos(gamma)`, so `lead*teeth/starts = pi*wheelPitchDiameter`. This corrects the previous inconsistency between the lead and tooth count. Sizing by axis distance solves for the larger-diameter branch of this relationship, including the wheel profile-shift offset below. Existing worm sets will therefore change wheel diameter or worm diameter, and may need their mates updated. Variables include `WormPitchDiameter`, `WheelPitchDiameter`, `CenterDistance`, `LeadAngle`, signed `WheelPerWormTurn`, dimensionless `WheelProfileShift`, and length `WheelProfileShiftDistance`, with the configured prefix.

**Wheel profile shift coefficient** is available for **Worm set**, with default `0`. It follows the normal-module convention in [KHK Table 4.24](https://khkgears.net/new/gear_knowledge/gear_technical_reference/calculation_gear_dimensions.html): for coefficient `x` and the entered module `m`, the generating offset is `x*m`, and `centerDistance = (wormPitchDiameter + wheelPitchDiameter)/2 + x*m`. The wheel throat radius is `wheelPitchDiameter/2 + (1 + addendumCoefficient + x)*m`. The wheel envelope and thread-tip sweeps are recalculated at the shifted center distance for the selected worm profile.

- **Size by worm pitch diameter:** the worm and both reference pitch diameters stay fixed. Positive shift increases the center distance and throat radius by `x*m`; negative shift decreases them. The automatic rim follows the throat; an explicitly specified rim diameter stays fixed.
- **Size by axis distance:** the requested shaft spacing stays fixed and the worm diameter is solved again. Positive shift generally requires a smaller worm; negative shift requires a larger one on the supported branch.
- **Shift 0:** preserves unshifted sizing for the selected tooth and blank options. To reproduce the earlier geometry, also turn off the two new options described below. This setting is separate from the addendum coefficient and does not apply a profile shift to the standalone worm.

The input range is `-1.5` to `1.5`, but individual combinations can still fail root-radius, tooth-land, interference, or fitting checks. Shift does not bypass these checks or change face width. `python/test_worm_shift.py` covers the published reference sizing example, both sizing modes, zero-shift compatibility, positive/negative shifted cutter fits, handedness, contact and sampled swept interference. For the original 0.3/33/1/5/8 case, shifts `-0.25` and `+0.25` pass the local cutter checks. For the three-start/12 mm worm/20 teeth/5 mm face case, `+0.25` and `+0.5` pass the local contact checks, while `-0.25` is rejected for undercut/interference. Shifted geometry still requires live Onshape regeneration.

**Wheel backlash** is the total circumferential play at the wheel reference pitch circle with the worm held fixed. The input defaults to 0 mm. At pitch radius `R`, backlash `j` allows nominal wheel rotation of `j/R` radians between opposite contacts. For example, at a 10 mm pitch radius, 0.05 mm gives about 0.286° total, or 0.143° each way from the centered position. The feature removes equal amounts from the two wheel flanks by broadening the virtual generating thread. The physical worm, shaft spacing, pitch diameters and wheel blank dimensions stay fixed. **Clearance coefficient** controls radial tip/root clearance separately. The feature rejects allowances that consume the generating thread's root land or wheel top lands. In the 0.5 mm module, 20-tooth, 8 mm shaft-spacing example with a 12 mm rim and 5 mm face, 0.03 mm passes the local fit and 0.05 mm removes the top land at a rim shoulder.

With both new options off, for a wheel whose contact flanks reach both side faces, one cell has six patches: two contact flanks, two thread-edge sweeps, the root and the top land. Tensor Hermite B-splines are refined until sampled midpoint error is below 0.0005 mm, then patterned and enclosed. Off-midpoint approximation checks are in the tests. The generated tooth flanks have a throat even when the blank outside is cylindrical; **Curved wheel outside** additionally curves the tooth tips. The default wheel has zero designed backlash. These checks cover nominal geometry. Manufacturing tolerances and load capacity need separate validation.

Wider wheels, and all sets with either new option enabled, use a bounded tooth-space cutter subtracted from the selected blank at the requested full width. At each wheel radius and axial position, the cutter finds the angular extremes of the worm's swept solid, including both flank contacts and thread-tip endpoints. For the cylindrical blank, its four side patches are fitted to a 0.00025 mm sampled error threshold, capped outside the actual blank, patterned once and subtracted together. The fitter tries 4, 8, 16, 32, then 64 subdivisions and stops at the first accepted fit. The 64-subdivision fallback costs more computation and creates larger spline grids; it is used only when the earlier levels fail. Boolean intersection with the blank allows the working teeth to terminate inside the side faces and retains the uncut side material. The cutter roof must clear the worm root cylinder; unsupported addendum/clearance combinations still give an explicit error. No face-width clamp or hidden parameter change is applied.

The following numerical regression results use the legacy OpenSCAD proportions and cylindrical blank (both new options off). The shifted case with **module 0.57 mm, 18 teeth, 1 start, face 5 mm, pressure 20 degrees, clearance 0.25, addendum 0, wheel shift -0.14, axis distance 8 mm** passed sizing but failed the old 32-subdivision fitting limit. Its maximum sampled fitting error was 0.00044675 mm at 32 subdivisions. At 64 it is 0.00021463 mm, with off-grid deviation 0.00021694 mm and sampled swept-worm penetration 0.00040536 mm. `python/test_worm_fitting.py` covers the preserved parameters, previous failure, closure, off-grid error and swept clearance. This fixes the reproduced numerical rejection; the larger surfaces still need live Onshape regeneration.

The regression case **module 0.3 mm, 33 teeth, 1 start, 5 mm face width, 20° pressure angle, 8 mm axis distance**, with default clearance/addendum, now passes the numerical cutting-surface checks. Its worm pitch diameter is 6.087958 mm. `python/test_worm_wide.py` checks preserved dimensions, closed cutter seams, handedness, dense swept-worm angular coverage, and fitted-boundary interference. These checks do not execute Onshape's surface enclosure or Boolean operations.

This case subsequently failed in Onshape at the worm's `opEnclose`, before wheel generation. The worm now sews the matching side edges with a surface union, checks that only the two end rims remain open, fills those rims, and unions the caps with `makeSolid: true`. Downstream operations track the surviving tool body because a union preserves its identity. `python/test_native_splines.py` checks the compacted boundary curves and planar, closed end loops for this case and a three-start worm in both hands. These are numerical preconditions for sewing; the revised Onshape operations still require live regeneration.

The generator rejects overlapping tooth spaces, unsupported cutting-surface domains, unresolved approximation error, and sampled swept interference in the local envelope path. For an undercut/interference error, reduce face width or starts, or increase worm diameter. For example, module 1, 20 wheel teeth, 3 starts, worm pitch diameter 12 mm and face 5 mm passes the numerical checks. The more aggressive 6-start/12 mm/5 mm case is rejected; 6 starts with a 24 mm worm passes. These guards prevent silently keeping a local contact solution that lies inside another phase of the worm's swept volume.

![Numerical preview of the three-start case](images/worm-set-3-start-preview.png)

This preview evaluates the mathematical surfaces; it is not an Onshape screenshot.

## Curved wheel tips and standard tooth depth

New worm sets default to **Standard worm tooth proportions** and **Curved wheel outside**. When updating an existing feature, check these switches explicitly. Turn both off to retain the previous OpenSCAD-profile/cylindrical-blank construction. The standalone **Worm** feature retains its legacy proportions.

With standard proportions, `wormTipRadius = d/2 + (1 + head)*m` and `wormRootRadius = d/2 - (1 + clearance)*m`. At head 0 and clearance 0.25, the radial tooth depth is `2.25*m`. The straight axial flanks use `tan(axialPressureAngle) = tan(normalPressureAngle)/cos(leadAngle)` and half the axial pitch as thread thickness at the reference cylinder. The generating hob extends the worm tip by `clearance*m` along the same working flanks to cut wheel-root clearance; this extension does not enlarge the actual worm. With zero head, wheel throat-to-root depth is also `2.25*m`. These are nominal full-depth ZA-style proportions, not a reconstruction of an unidentified manufactured worm. See [KHK Table 4.24](https://khkgears.net/new/gear_knowledge/gear_technical_reference/calculation_gear_dimensions.html) and [eAssistant's worm geometry descriptions](https://www.eassistant.eu/fileadmin/dokumente/eassistant/etc/HTMLHandbuch/en/eAssistantHandbch13.html).

The wheel's **throat diameter** is measured at the middle of its concave outside; its **rim diameter** is larger. The old cylindrical blank used the throat diameter across its entire width, which explains the roughly 11 mm outside measurement for a module-0.5, 20-tooth example. A curved blank is now revolved from an exact circular meridian, keeping the requested face width. For axial coordinate `w`, center distance `a`, throat radius `rt`, and maximum rim radius `R`, its outside radius is `min(R, a - sqrt(max(0, (a-rt)^2 - w^2)))`. This keeps the curved tooth tips clear of the worm root cylinder; cylindrical shoulders limit the outside at the rims.

The automatic maximum rim diameter is `throatDiameter + module`, one common sizing rule in KHK's table, not a universal requirement. Enable **Specify wheel rim diameter** to enter a measured maximum, such as **12 mm**. The rim must exceed the throat and remain below twice the axis distance. A narrow face may not reach the specified maximum; the exported `WheelOutsideDiameter` reports the blank's reachable diameter. Specifying a rim does not change the module, shaft spacing, tooth count or center throat.

Curved-blank cutters use a smooth closure outside the blank and adaptive nonuniform Hermite intervals. All four patches share axial knots along their seams. Each patch refines its own intervals across the tooth space. Each accepted cell passes three interior checks below 0.000125 mm; independent off-grid checks remain below 0.0005 mm. Refinement is bounded and rejects unresolved surfaces without changing dimensions. Removing redundant join controls with double knots preserves these nonuniform surfaces because the derivative offsets are scaled by each interval's length; independent de Boor comparisons cover this identity.

`python/test_worm_throat.py` checks full-depth proportions, unchanged actual working flanks under hob extension, 12 mm rim and throat dimensions, root-cylinder clearance, cutter closure, fitted seams, nonuniform compaction, both hands, narrow blanks, and the fine-pitch/three-start/shifted cases with the new options. For the module-0.5 custom-rim example, off-grid error is 0.00012350 mm; maximum sampled penetration is 0.00020025 mm against the actual worm and 0.00028386 mm against the extended hob. These are numerical approximation residuals. Live Feature Studio compilation, revolved-blank validity, cutter enclosure, subtraction, placement, bores, mates and timing remain unverified. Regenerate this reported example first, then the variants listed below.

## Matching an existing worm

An illustrative setup is **module 0.5 mm, 20 teeth, 1 start, face 5 mm, pressure angle 20 degrees, clearance 0.25, head 0, shift 0, axis distance 8 mm**, with both new switches on and a **12 mm custom rim**. It calculates:

| Dimension | Calculated value |
| --- | --- |
| Worm pitch / outside / root diameters | 5.964679 / 6.964679 / 4.714679 mm |
| Wheel center throat / maximum rim diameters | 11.035321 / 12.000000 mm |
| Wheel center root diameter | 8.785321 mm |
| Wheel center tooth depth | 1.125000 mm |

The actual part's tooth count is still unconfirmed; this example is not a verified replacement specification. Added output variables are `WormOutsideDiameter`, `WormRootDiameter`, `WheelThroatDiameter`, `WheelOutsideDiameter`, and `WheelRootDiameter` (with the chosen prefix). Wheel dimensions describe the designed blank and generating root; measure the regenerated solid to confirm surviving lands.

With standard proportions off, the OpenSCAD-compatible worm uses `rootDiameter = pitchDiameter - 2*(1 + clearance)*module` and `outsideDiameter = rootDiameter + 2*(2 + addendumCoefficient)*module`. Its radial whole tooth depth is therefore `(2 + addendumCoefficient)*module`. Increasing clearance at fixed pitch diameter moves both root and tip inward; it does not independently deepen the thread. These proportions differ from the standard full-depth `2.25*module` example. Wheel profile shift is also separate from worm tooth depth.

For example, a worm with a 7 mm outside diameter and a 4.7 mm root diameter has a radial tooth depth of 1.15 mm. A standard module-0.5 worm has a depth of 1.125 mm and would have a 4.75 mm root at that outside diameter. Confirm axial pitch, tooth count, shaft spacing and throat and rim diameters before using those proportions for a replacement wheel. The shared addendum setting changes both worm depth and wheel blank.

## Construction by gear family

| Family | Construction |
| --- | --- |
| Spur external involute with runout | Pattern one swept tooth-space cutter and subtract from the cylindrical shaft blank |
| Spur external involute without runout, straight internal involute, spur rack-and-pinion pinion, planetary | Equation-derived smooth flank curves and circular lands; one profile extrusion |
| Spur cycloid, timing pulley, lantern, hypocycloid disk | Existing sampled profile extrusion |
| Helical external/internal involute, cycloid and rack-and-pinion pinion | Patterned screw-surface tooth cell; no section loft |
| Involute/cycloid racks and rack-and-pinion rack | Oblique extrusion; two joined extrusions for a double-helix rack |
| Worm | Four equation-driven side surfaces per start, sewn together and capped, then joined into a solid |
| Worm wheel | Generated contact/edge envelope; standard/curved/wide cases subtract bounded tooth-space cutters from a revolved or cylindrical blank |
| Straight bevel and bevel set | Revolved blank with cone-normal tooth heights and back-cone ends, cut with patterned homothetic tooth spaces |
| Crown | Section loft for the changing cutter, patterned once and subtracted from the blank |

A loft or a Boolean cut is appropriate where the geometry requires it. The costly repeated full-profile lofts have been removed from cylindrical helicals and translated racks.

## Worm set performance

For curved wheels, the fitter sizes each flank, floor, and roof across the tooth space independently. At a shared edge, both surfaces use the same axial knots and boundary derivatives. Each cell still has three interior error checks with a 0.000125 mm acceptance threshold. When another interval splits, the fitter reuses a passing result only for a cell with the same four corners on the same surface. Its Hermite controls depend only on those corners' derivatives and interval lengths.

The standard-proportion fitter uses the generating-rack approach illustrated by Younseo Lee’s *Worm Gear v2.0*. The workbench derives section-contact equations for its normal-module convention, phase and wheel coordinates. Each section checks all resolved contact branches and both hob-tip endpoints. If the solver encounters a pole or cannot resolve a branch, it evaluates the swept envelope.

For a centered standard hob, changing the sign of the axial coordinate exchanges the flanks. The fitter reuses the opposite section and computes both symmetric thread-tip endpoints together. The default set (module 1 mm, 20 teeth, one start, 12 mm worm pitch diameter, 5 mm face, 20° pressure angle, automatic curved rim and zero backlash) required 8,338 direct angle solves versus 13,381 at `7dac13c`. Nine alternating cold trials per version gave median Python fitting times of 0.211 s and 0.264 s respectively. Operation counts were collected separately. Both fits produced 6,996 compact control points, with maximum corresponding control-point difference below 0.000000001 mm. The reported Onshape regeneration time for the previous default is about 15 s. It includes kernel operations. Timing the updated feature in Onshape is still pending.

To reproduce the default-set comparison, run:

```sh
python3 python/benchmark_worm_fit.py --baseline 7dac13c --case default --repeat 9
```

This benchmark requires the Git history and measures only Python fitting. For actual Onshape stage times, temporarily set `WORM_SET_TIMING = true` in `featurescript/studio.fs`, rebuild `gear.fs`, paste and commit the Feature Studio, and regenerate the worm set. Inspect the FeatureScript notices for `worm solid`, `wheel fit`, `cutter solid`, `cutter pattern`, `wheel subtraction`, and `total`. The narrower-wheel path instead reports `wheel envelope checks`, `wheel fit`, and `wheel solid`. These use Onshape's documented [startTimer and printTimer](https://cad.onshape.com/FsDoc/library.html#startTimer-string) functions. Timing is disabled by default and does not add parameters to the gear dialog. Turn it off after profiling.

## Check the profiles

The spur, worm, wheel and shared construction checks need only the Python standard library:

```bash
python3 -m unittest discover -s python -p 'test_worm*.py' -v
python3 -m unittest discover -s python -p test_screw_gear.py -v
python3 -m unittest discover -s python -p test_bevel.py -v
python3 -m unittest discover -s python -p test_spur_profile.py -v
python3 -m unittest discover -s python -p test_spur_entities.py -v
python3 -m unittest discover -s python -p test_spur_runout.py -v
python3 -m unittest discover -s python -p test_gear_chamfers.py -v
python3 -m unittest discover -s python -p test_gear_placement.py -v
python3 -m unittest discover -s python -p 'test_planetary*.py' -v
python3 -m unittest discover -s python -p test_featurescript_export.py -v
python3 -m unittest discover -s python -p test_helical_smooth.py -v
python3 -m unittest discover -s python -p test_native_splines.py -v
python3 -m unittest discover -s python -p test_wave_spring.py -v
```

The existing FreeCAD comparisons additionally need `numpy` and `pygears` from freecad.gears 1.4 on the Python import path:

```bash
git clone https://github.com/looooo/freecad.gears.git .local/freecad.gears
git -C .local/freecad.gears checkout --detach 4164073946282ee6e88594b0f7d1774a60b04f76
PYTHONPATH=.local/freecad.gears python3 python/test_gear_math.py
```

The numerical preview can be regenerated with `python3 python/render_gear_preview.py` when NumPy and Matplotlib are installed.

For a live backlash check, regenerate the default set at 0 and 0.05 mm. Hold the worm fixed and rotate the wheel between first flank contacts. With the default wheel pitch radius of approximately 10.035 mm, the nominal total rotation at 0.05 mm backlash is 0.285°. Repeat for the opposite hand, an axle hole, nondefault placement and axis-distance sizing. Check both members are solids. Use identical settings at zero backlash to compare regeneration time with the published baseline.

After pasting the updated studio into Onshape, regenerate the three-start regression case above, then both handedness settings, an axle hole and a nondefault location. Check worm sets sized by both diameter and axis distance. For the shared gear path, check external/internal and cycloid helicals, both opposite directions, a double helix, and a helical rack-and-pinion. Confirm one solid per gear, smooth flanks, correct holes and rims, planar ends and reversal at the double-helix midplane. The numerical tests do not validate FeatureScript compilation, surface enclosure or regeneration timing in Onshape.

For smooth spurs, check external/internal involutes, a zero-helix rack-and-pinion, and both planetary feature entry points. Include **Generate root from rack cutter** on/off for the external gear and pinion, profile shift, backlash, axle hole, opposite direction and nondefault placement. Changing **Points per flank** must leave the new spur outline unchanged. Verify one solid per gear and an open internal bore. The numerical checks include modules 0.1–30 mm, 4–300 teeth, shifted teeth, internal tooth spaces and dense curve-error checks.

The rounded spur root has local numerical coverage for cutoff and tangency, spline contact with the rolling cutter, and positive and negative shifts. Live Onshape verification is pending. Create 10- and 20-tooth straight external gears at module 1 mm and 20° pressure angle, accepting the default 0.38 coefficient. During creation, switch to a helical gear and a rack-and-pinion to check their defaults, then test an explicit zero and a custom coefficient. Reopen saved simplified, sharp-cutter and rounded-cutter gears and compare their root profiles with the originals.
