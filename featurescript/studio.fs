FeatureScript 3095;
import(path : "onshape/std/common.fs", version : "3095.0");

// Edit the files in featurescript/ and rebuild gear.fs with tools/build_featurescript.py.

// Enable temporarily to print worm-set stage times in FeatureScript notices.
const WORM_SET_TIMING = false;

function wormSetTimer(stage is string, begin is boolean)
{
    if (WORM_SET_TIMING)
    {
        if (begin)
            startTimer("Worm set: " ~ stage);
        else
            printTimer("Worm set: " ~ stage);
    }
}

/*
 * Gear workbench for Onshape.
 *
 * FeatureScript port of the FreeCAD Gear workbench (FCGear, freecad.gears).
 * Involute, rack, cycloid, lantern, crown, timing (GT and HTD),
 * hypocycloid, and planetary layout follow that workbench's geometry.
 * The Python checks in python/test_gear_math.py compare the same profiles
 * to pygears.
 * Legacy worm profiles and lead follow Getriebe.scad v2.3 by Dr Jörg Janssen
 * (janssen86). Upstream library license: CC BY-NC-SA.
 * https://www.thingiverse.com/thing:1604369
 *
 * Straight bevels use a developed back-cone involute approximation.
 * The tooth spaces taper toward the apex and are cut from a conical blank. A bevel set builds both gears on one apex: the pinion axis
 * is Z, and the gear axis is swung toward X by the shaft angle.
 *
 * GPL-3.0-or-later. Derived from https://github.com/looooo/freecad.gears
 * Full license: https://www.gnu.org/licenses/gpl-3.0.txt
 */

export enum GearType
{
    annotation { "Name" : "External involute" }
    EXTERNAL,
    annotation { "Name" : "Internal involute" }
    INTERNAL,
    annotation { "Name" : "Involute rack" }
    RACK,
    annotation { "Name" : "Rack and pinion" }
    RACK_PINION,
    annotation { "Name" : "Cycloid" }
    CYCLOID,
    annotation { "Name" : "Cycloid rack" }
    CYCLOID_RACK,
    annotation { "Name" : "Straight bevel" }
    BEVEL,
    annotation { "Name" : "Bevel set" }
    BEVEL_SET,
    annotation { "Name" : "Crown" }
    CROWN,
    annotation { "Name" : "Worm" }
    WORM,
    annotation { "Name" : "Worm set" }
    WORM_WHEEL,
    annotation { "Name" : "Timing pulley" }
    TIMING,
    annotation { "Name" : "Lantern" }
    LANTERN,
    annotation { "Name" : "Hypocycloid drive" }
    HYPOCYCLOID,
    annotation { "Name" : "Planetary" }
    PLANETARY
}

export enum WormSetSize
{
    annotation { "Name" : "Worm pitch diameter" }
    PITCH_DIAMETER,
    annotation { "Name" : "Axis distance" }
    AXIS_DISTANCE
}

export enum TimingProfile
{
    annotation { "Name" : "GT2" }
    GT2,
    annotation { "Name" : "GT3" }
    GT3,
    annotation { "Name" : "GT5" }
    GT5,
    annotation { "Name" : "GT8" }
    GT8,
    annotation { "Name" : "HTD 3 mm" }
    HTD3,
    annotation { "Name" : "HTD 5 mm" }
    HTD5,
    annotation { "Name" : "HTD 8 mm" }
    HTD8
}

const DEFAULT_SPUR_CUTTER_TIP_COEFFICIENT = 0.38;

const MODULE_BOUNDS = { (millimeter) : [0.1, 1, 30] } as LengthBoundSpec;
const WIDTH_BOUNDS = { (millimeter) : [0.2, 5, 500] } as LengthBoundSpec;
const TEETH_BOUNDS = { (unitless) : [4, 20, 300] } as IntegerBoundSpec;
const SHIFT_BOUNDS = { (unitless) : [-1.5, 0, 1.5] } as RealBoundSpec;
const CLEARANCE_BOUNDS = { (unitless) : [0, 0.25, 1] } as RealBoundSpec;
const HEAD_BOUNDS = { (unitless) : [-1, 0, 1] } as RealBoundSpec;
const GEAR_PRESSURE_ANGLE_BOUNDS = { (degree) : [5, 20, 45] } as AngleBoundSpec;
const HELIX_BOUNDS = { (degree) : [-60, 0, 60] } as AngleBoundSpec;
const POINT_BOUNDS = { (unitless) : [4, 12, 30] } as IntegerBoundSpec;
const MATE_BOUNDS = { (unitless) : [0, 0, 300] } as IntegerBoundSpec;
