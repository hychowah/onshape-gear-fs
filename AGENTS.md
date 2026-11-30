# Onshape FeatureScript development guide

These instructions apply throughout this repository. Read this file and the relevant parts of `docs/technical-reference.md` before changing geometry. Preserve the user's requested dimensions and distinguish numerical correctness from successful Onshape regeneration.

## Publishing to GitHub

Push only when the user explicitly authorizes the release and its destination.

1. Use the clean publication worktree. Verify `git symbolic-ref HEAD` reads `refs/heads/publication` and `git status --porcelain` is empty. The initial public version includes the smooth straight-bevel fix. For later releases, port reviewed changes onto this branch without merging private history.
2. Compare `git rev-parse HEAD` with the reviewed release commit. Check `git rev-list --max-parents=0 HEAD` against the original publication root. For subsequent releases, verify the previously published tip is an ancestor and inspect every outgoing commit, including files added and removed between releases. Check for credentials, contact details, machine-specific paths and private screenshots or references. Preserve source credits and license notices.
3. Run `python3 tools/build_featurescript.py --check` and the relevant geometry tests. Verify the expected feature changes are present in the exported `gear.fs` at the reviewed commit. Report pending live Onshape checks.
4. Confirm `git remote get-url --push --all origin` lists the single intended repository and the destination branch is `main`. Send only `git -c push.followTags=false push origin refs/heads/publication:refs/heads/main`. Stop on an identity, ancestry or export mismatch or a non-fast-forward update. Never push all branches, mirror the repository, send tags or bypass a pre-push hook.

The original multi-worktree repository has a shared local pre-push hook. It checks the exact release recorded in the local Git setting `gear.publicationTip`. Update that setting only after review and approval of a new release commit. Fresh clones must perform the same checks and do not inherit local hooks or settings.

## Repository map

- Edit the canonical `.fs` fragments in `featurescript/`. Gear families have named files, shared geometry has its own files, and `gear_feature.fs` holds the main dialog and dispatcher. Register new fragments once in `featurescript/order.txt`.
- Rebuild the tracked `gear.fs` with `python3 tools/build_featurescript.py` before running source-wiring tests or committing. Use `python3 tools/build_featurescript.py --check` to verify the export. Users paste the single generated `gear.fs` into Onshape. Keep the FreeCAD/OpenSCAD attribution and license notices.
- `python/gear_math.py`, `spur_profile.py`, `smooth_spline.py`, `screw_gear.py`, and `worm_envelope.py` provide local numerical models. They are not a FeatureScript compiler or an Onshape geometry kernel.
- `python/test_*.py` checks equations, approximation error, boundaries, and selected source wiring. See `docs/technical-reference.md` for commands and dependencies.
- `Screenshot*.png` contains user evidence. Inspect the newest relevant screenshot, record its parameters, and compare its error stack with the current source. Uploaded Feature Studio line numbers can differ from local line numbers.
- `README.md` covers installation and first use. `docs/technical-reference.md` records construction methods, supported cases, and validation limits. Update the reference when behavior, supported cases, or validation limits change.

## FeatureScript API and units

Use [Onshape's standard library documentation](https://cad.onshape.com/FsDoc/library.html) to verify unfamiliar operations, query behavior, enum names, and argument types. Do not invent API options or assume another CAD library has the same semantics. Check compatibility with the FeatureScript and import versions at the top of `gear.fs`; do not change them casually.

This repository's equation helpers generally use plain numbers in millimeters and radians. Convert UI lengths through `mm(...)`, angles through division by `radian`, and restore length units when passing geometry into kernel operations. Follow existing `fsSin`, `fsCos`, and related wrappers. Keep unit-bearing vectors separate from dimensionless directions. Derivatives must use the same parameterization and units as their curves.

Give every operation a unique, stable hierarchical `Id`. Preserve parent IDs that downstream `qCreatedBy` queries use. Reusing an operation ID or changing an ID hierarchy can break regeneration or body selection even when the equations are correct.

## Choose geometry operations from the shape

| Shape | Preferred construction in this repository |
| --- | --- |
| Straight involute gear | Equation-derived closed sketch and one extrusion |
| Cylindrical helical gear | Smooth transverse curves under screw motion, closed into a solid |
| Straight or helical rack | Straight or oblique extrusion; two joined halves for a double helix |
| Worm | Archimedean transverse profile under screw motion |
| Worm wheel | Envelope of the mating worm, with bounded tooth-space cutters for wider blanks |
| Tapered bevel or changing crown cutter | Loft where the cross-section actually changes |

An equation defines the intended geometry; it does not require a separate cut for every sample. Use native lines and arcs where exact, and smooth splines for nonpolynomial curves. Involutes and helices are approximated by these polynomial splines, so retain explicit error budgets. OpenSCAD's faceted mesh construction is a dimensional reference, not a recipe that can be copied directly into CAD boundary representations.

Before changing a shared path, inspect its callers. Spur profiles also feed rack-and-pinion and planetary features. Helical paths also serve internal and cycloid gears. Preserve bores, internal rims, handedness, placement, and mate-connector ownership.

## Smooth curves and surface continuity

- Numerical sample count and CAD entity count are different. Many short sketch curves can produce many extruded faces even when their endpoints are tangent. Prefer one smooth curve per intended flank; keep real corners separate.
- `involuteSmoothCurves` supplies the shared spur/helical curve definitions. `commitSpurProfile` uses one `skFitSpline` per curved flank with interpolation parameters and endpoint derivatives. Do not reintroduce one sketch entity per approximation span.
- Check positional agreement at every patch boundary and the required derivative continuity at internal joins. Equal knot multiplicities alone do not prove smoothness.
- For cubic splines, simple interior knots permit C2 continuity and double knots permit C1. The repository's Hermite construction has redundant join controls: `compactHermiteGrid` and `wormSplineKnots` remove those controls and reduce triple interior knots to double knots without changing the surface. This identity requires matching derivatives in the global parameter. For adaptive nonuniform wheel grids, derivative offsets scale with each interval length and `wheelNodeKnots` supplies the matching knots; `test_worm_throat.py` checks compaction independently. Do not apply it blindly to arbitrary spline data.
- When changing knots, control grids, or parameterization, compare old and new surfaces with an independent spline evaluator. Include off-grid points, end boundaries, cyclic seams, and both handedness settings.
- Confirm whether screenshot lines are actual face boundaries, separate bodies, or display tessellation before diagnosing them as fragmented cuts.

## Close surfaces and track the resulting body

The distinction between a geometrically closed set of surfaces and a valid topological solid matters. Numerical boundary checks cannot establish that Onshape successfully sewed the surfaces.

For patches intended to meet at matching edges, the worm currently uses this sequence:

1. Create the side sheets and retain their body queries.
2. Join them using `opBoolean` with `BooleanOperationType.UNION` and `makeSolid: false`.
3. Check for one sheet body. Select its open edges with `qEdgeTopologyFilter(..., EdgeTopology.ONE_SIDED)` and verify that they lie only on the two end planes.
4. Fill each end from the shell's actual rim edges.
5. Union the shell and caps with `makeSolid: true`. Require one solid and no remaining sheets.

Surface union requires coincident or overlapping edges. `makeSolid: true` is an attempt to form a solid, not a guarantee. `opEnclose` remains useful for other constructions; do not replace every enclosure merely because one case fails. See the official [Boolean operation contract](https://cad.onshape.com/FsDoc/library.html#opBoolean-Context-Id-map).

A union preserves the identity of the earliest merged tool. Do not assume `qCreatedBy(booleanId, EntityType.BODY)` selects its result. Retain the input body queries and return the surviving solid explicitly, as `wormSurfaceSolid` does. Do not retain only a `BodyType.SHEET`-filtered query and expect it to select the body after conversion to a solid. Check the same query through bores, transforms, naming, and mate creation.

Construct end caps from existing boundary edges instead of independently refitting another outline. Do not hide gaps with arbitrary tolerance increases. Diagnose mismatched seams, self-intersections, degenerate edges, or inappropriate surface operations first. Avoid blanket exception suppression that replaces an invalid part with a plausible-looking approximation.

## Worm and wheel conventions

Standalone worms and the legacy worm-set option follow the Archimedean profile in Janssen’s `Getriebe.scad` v2.3. Standard worm sets instead use full-depth axial flanks, normal pressure angle and half-pitch reference thread thickness; their generating hob extends only the tip for wheel-root clearance. Preserve the actual working flanks and keep actual-worm versus hob dimensions distinct. With module `m`, starts `s`, and worm pitch diameter `d`, the lead angle is `asin(m*s/d)` and lead is `pi*d*tan(leadAngle)`. The wheel pitch diameter is `m*teeth/cos(leadAngle)`. Axis-distance sizing must solve the same relationship; do not mix incompatible pitch conventions.

The legacy worm's radial tooth depth is `(2 + head)*module`, independent of clearance. Legacy clearance moves both its root and tip radii at fixed pitch diameter. Standard-proportion worms instead have depth `(2 + head + clearance)*module`; their tip stays fixed as clearance deepens the root. Do not describe that setting as independently deepening the root or promise that wheel profile shift matches measured worm diameters. The shared addendum affects both the worm and wheel blank; measured-worm fitting requires explicit treatment of that coupling.

`wheelShift` is the normal wheel profile-shift coefficient, default zero. Apply its physical offset `module*wheelShift` to both the generating center distance and the wheel blank radius. With worm diameter fixed, preserve reference pitch diameters and the worm profile. With axis distance fixed, solve for the worm diameter using the shifted distance equation; its bisection upper bound uses `2*(axisDistance - module*wheelShift)`. Regenerate the envelope at that center distance, rather than translating a previously generated wheel. Keep the interference checks active. See `python/test_worm_shift.py` and the reference convention linked in `docs/technical-reference.md`.

The wheel is generated from the mating worm motion, with an extended hob tip when standard proportions are enabled. The curved outside is a separately revolved blank: distinguish center throat diameter from maximum rim diameter, and report the reachable rim for narrow widths. Never increase throat diameter merely to match a measured rim. A rotated spur or generic helical tooth is not a substitute for a conjugate wheel. Preserve the generating coordinate systems, relative rotation sign, and thread phase. Validate contact and interference over the swept motion, including thread-tip endpoints, rather than just at one meshing pose.

A wide blank may extend beyond the domain of a local contact-flank parameterization. That alone does not make the requested face width invalid. The bounded cutter path retains the full blank width and lets the generated teeth terminate inside the side faces. Do not silently clamp face width, axis distance, or tooth count to make a failing operation succeed.

## Debugging and validation

Start with the first failing operation in the stack. A failure inside `wormSurfaceSolid`, called by `buildWormWheel`, occurs before the wheel is built. Separate parameter/domain errors, equation errors, spline fitting errors, topology errors, and body-query errors. A generic `BOOLEAN_INVALID` message alone does not identify which geometry is invalid.

Keep these regression cases available:

| Case | Parameters and purpose |
| --- | --- |
| Fine-pitch worm set | Module 0.3 mm, wheel teeth 33, starts 1, face 5 mm, pressure angle 20 degrees, axis distance 8 mm, clearance 0.25, addendum 0. Worm pitch diameter approximately 6.087958 mm. Reported worm `opEnclose` failure; revised sewing still needs live confirmation. |
| Shifted 18-tooth set | Module 0.57 mm, teeth 18, starts 1, face 5 mm, pressure 20 degrees, clearance 0.25, addendum 0, wheel shift -0.14, axis distance 8 mm. Sizing passes; the former 32-step cutter fit failed. The 64-step fallback passes local accuracy/clearance tests and still needs live regeneration. |
| Three-start worm set | Module 1 mm, wheel teeth 20, starts 3, worm pitch diameter 12 mm, face 5 mm, pressure angle 20 degrees. Checks the generating envelope and phase. |
| Helical involute | Module 1 mm, teeth 20, face 5 mm, pressure and helix angles 20 degrees. Checks smooth shared profiles and screw motion. |

Run the relevant tests listed in `docs/technical-reference.md`. For worm or surface-boundary changes:

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s python -p 'test_worm*.py' -v
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s python -p test_native_splines.py -v
git diff --check
```

The legacy `test_gear_math.py` additionally requires NumPy and the external `pygears` reference checkout. Do not describe an unavailable dependency as a failed geometry regression. Run the shared spur/helical tests when changing their common functions. Add regressions for actual failure mechanisms or geometric invariants, rather than tests that only restate implementation details.

Report validation in three distinct levels:

- **Numerical checks:** equations, dimensions, approximation bounds, matching boundaries, sampled contact and interference.
- **Local source checks:** syntax-oriented inspection, argument/query wiring, and whitespace. These do not compile FeatureScript.
- **Live Onshape checks:** Feature Studio compilation, Part Studio regeneration, solid counts, topology, placement, holes, mates, and measured time.

Do not claim a kernel fix works, a feature compiles, or generation is faster based only on Python tests. A successful test in another CAD kernel also does not prove Parasolid/Onshape success. If live access is unavailable, state which local checks passed and which exact case still needs regeneration. Keep this status current in `docs/technical-reference.md` as the user supplies new evidence.

After a geometry change, live checks should cover the reported case first, then relevant variants: opposite hand/direction, axle hole, nondefault location, and diameter versus axis-distance sizing. For shared gear changes, include external/internal gears, double helices, and the other feature entry points using that path. Use measured regeneration times with the exact parameters when discussing performance.

For worm-set performance work, `WORM_SET_TIMING` in `featurescript/studio.fs` enables optional stage timers; see `docs/technical-reference.md`. `python/benchmark_worm_fit.py` compares local fitting against a selected Git revision (default `HEAD`). The wide-wheel fitter caches node derivatives across dyadic refinement and rejects coarse grids early. Keep its cache local to one parameter set, and require all four patches to pass before accepting a fit. Preserve the bisection accuracy and validate final control grids when optimizing the angular solver. Operation counts or Python timing do not establish Onshape speed.

Standard-proportion bounded cutters use direct section contacts (`wheelContactRadius`, `wheelContactSection`, `wheelDirectSpaceAngles`) before falling back to `wheelSweptSpaceAngles`. Keep the section cache inside the per-fit box. A contact-parameter pole or unresolved radial inverse must use the swept solver; do not join across the pole. Keep both tip endpoints and all discovered contact branches. Test against the independent swept parameterization, including the narrow midplane two-root case in `test_worm_direct.py`, rather than demanding exact equality to the older coarse search where it missed an extremum. `benchmark_worm_fit.py --baseline HEAD --case curved --repeat 5` compares working-tree changes to the committed fitter. This benchmark does not validate native sweeps, lofts or Onshape speed.
