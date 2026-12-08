annotation { "Feature Type Name" : "Gear", "Feature Name Template" : "Gear", "Editing Logic Function" : "gearEditLogic" }
export const gear = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
        annotation { "Name" : "Gear type", "UIHint" : UIHint.SHOW_LABEL }
        definition.gearType is GearType;

        annotation { "Name" : "Location", "Filter" : BodyType.MATE_CONNECTOR, "MaxNumberOfPicks" : 1 }
        definition.location is Query;

        annotation { "Name" : "Opposite direction", "UIHint" : UIHint.OPPOSITE_DIRECTION }
        definition.flip is boolean;

        annotation { "Name" : "Variable prefix", "Default" : "gear" }
        definition.varPrefix is string;

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL || definition.gearType == GearType.RACK || definition.gearType == GearType.CYCLOID || definition.gearType == GearType.CYCLOID_RACK || definition.gearType == GearType.BEVEL || definition.gearType == GearType.BEVEL_SET || definition.gearType == GearType.CROWN || definition.gearType == GearType.WORM || definition.gearType == GearType.WORM_WHEEL || definition.gearType == GearType.LANTERN || definition.gearType == GearType.PLANETARY || definition.gearType == GearType.RACK_PINION)
        {
            annotation { "Name" : "Module" }
            isLength(definition.module, MODULE_BOUNDS);
        }

        if (definition.gearType == GearType.TIMING)
        {
            annotation { "Name" : "Profile" }
            definition.timingProfile is TimingProfile;
        }

        if (definition.gearType != GearType.HYPOCYCLOID && definition.gearType != GearType.WORM && definition.gearType != GearType.PLANETARY && definition.gearType != GearType.RACK_PINION && definition.gearType != GearType.BEVEL_SET)
        {
            annotation { "Name" : "Number of teeth" }
            isInteger(definition.numTeeth, TEETH_BOUNDS);
        }

        if (definition.gearType == GearType.WORM || definition.gearType == GearType.WORM_WHEEL)
        {
            annotation { "Name" : "Worm starts", "Description" : "Number of threads on the worm. For a worm set, wheel teeth divided by starts gives the reduction ratio." }
            isInteger(definition.wormStarts, { (unitless) : [1, 1, 6] } as IntegerBoundSpec);
        }

        if (definition.gearType != GearType.HYPOCYCLOID)
        {
            annotation { "Name" : "Face width" }
            isLength(definition.height, WIDTH_BOUNDS);
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL || definition.gearType == GearType.RACK || definition.gearType == GearType.BEVEL || definition.gearType == GearType.BEVEL_SET || definition.gearType == GearType.CROWN || definition.gearType == GearType.WORM || definition.gearType == GearType.WORM_WHEEL || definition.gearType == GearType.PLANETARY || definition.gearType == GearType.RACK_PINION)
        {
            annotation { "Name" : "Pressure angle" }
            isAngle(definition.pressureAngle, GEAR_PRESSURE_ANGLE_BOUNDS);
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL || definition.gearType == GearType.RACK || definition.gearType == GearType.RACK_PINION || definition.gearType == GearType.CYCLOID || definition.gearType == GearType.CYCLOID_RACK)
        {
            annotation { "Name" : "Helix angle" }
            isAngle(definition.helixAngle, HELIX_BOUNDS);
            annotation { "Name" : "Double helix" }
            definition.doubleHelix is boolean;
            annotation { "Name" : "Module is the normal module", "Default" : false }
            definition.fromTool is boolean;
        }

        if (definition.gearType == GearType.EXTERNAL)
        {
            annotation { "Name" : "Tooth runout", "Default" : false,
                "Description" : "For straight teeth (0 degree helix), fade the tooth spaces into a round shaft beyond the full-depth face width." }
            definition.toothRunout is boolean;
            if (definition.toothRunout)
            {
                annotation { "Name" : "Runout length", "Description" : "Axial distance from the end of the full-depth teeth to the end of the grooves." }
                isLength(definition.runoutLength, WIDTH_BOUNDS);
                annotation { "Name" : "Plain shaft length", "Description" : "Additional cylindrical length beyond the grooves, at the tooth tip diameter." }
                isLength(definition.plainShaftLength, { (millimeter) : [0, 0, 500] } as LengthBoundSpec);
            }
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL)
        {
            annotation { "Name" : "Profile shift" }
            isReal(definition.shift, SHIFT_BOUNDS);
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL || definition.gearType == GearType.RACK || definition.gearType == GearType.CYCLOID || definition.gearType == GearType.CYCLOID_RACK || definition.gearType == GearType.BEVEL || definition.gearType == GearType.BEVEL_SET || definition.gearType == GearType.WORM || definition.gearType == GearType.WORM_WHEEL || definition.gearType == GearType.RACK_PINION)
        {
            annotation { "Name" : "Clearance coefficient" }
            isReal(definition.clearance, CLEARANCE_BOUNDS);
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL || definition.gearType == GearType.RACK || definition.gearType == GearType.CYCLOID || definition.gearType == GearType.CYCLOID_RACK || definition.gearType == GearType.WORM || definition.gearType == GearType.WORM_WHEEL || definition.gearType == GearType.LANTERN || definition.gearType == GearType.RACK_PINION)
        {
            annotation { "Name" : "Addendum coefficient", "Description" : "Internal gears in the FreeCAD workbench use about -0.4." }
            isReal(definition.head, HEAD_BOUNDS);
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL || definition.gearType == GearType.CYCLOID)
        {
            annotation { "Name" : "Backlash" }
            isLength(definition.backlash, { (millimeter) : [0, 0, 2] } as LengthBoundSpec);
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL || definition.gearType == GearType.CYCLOID || definition.gearType == GearType.CYCLOID_RACK || definition.gearType == GearType.BEVEL || definition.gearType == GearType.BEVEL_SET)
        {
            annotation { "Name" : "Points per flank", "Description" : "Spur and helical involute gears refine their curves automatically. For bevels this is the initial number of spline samples. It also controls sampled cycloid profiles." }
            isInteger(definition.flankPoints, POINT_BOUNDS);
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.RACK_PINION)
        {
            annotation { "Group Name" : "Tooth root", "Collapsed By Default" : false }
            {
                annotation { "Name" : "Generate root from rack cutter", "Description" : "Trace the root made by a rolling rack cutter. Clear for the simplified root." }
                definition.undercut is boolean;
                if (definition.undercut)
                {
                    annotation { "Name" : "Cutter tip radius coefficient", "Description" : "For straight teeth, cutter tip radius divided by module. Zero selects a sharp cutter tip." }
                    isReal(definition.cutterTipCoefficient, { (unitless) : [0, 0, 1] } as RealBoundSpec);
                }
            }
        }

        if (definition.gearType == GearType.RACK_PINION)
        {
            annotation { "Name" : "Pinion teeth" }
            isInteger(definition.pinionTeeth, TEETH_BOUNDS);
            annotation { "Name" : "Rack teeth" }
            isInteger(definition.rackTeeth, { (unitless) : [2, 10, 200] } as IntegerBoundSpec);
            annotation { "Name" : "Pinion profile shift" }
            isReal(definition.pinionShift, SHIFT_BOUNDS);
        }

        if (definition.gearType == GearType.INTERNAL || definition.gearType == GearType.RACK || definition.gearType == GearType.CYCLOID_RACK || definition.gearType == GearType.CROWN || definition.gearType == GearType.PLANETARY || definition.gearType == GearType.RACK_PINION)
        {
            annotation { "Name" : "Thickness" }
            isLength(definition.thickness, WIDTH_BOUNDS);
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL)
        {
            annotation { "Name" : "Mating teeth", "Description" : "0 hides the mate. A mate connector is placed at the operating center." }
            isInteger(definition.mateTeeth, MATE_BOUNDS);
            annotation { "Name" : "Mating profile shift" }
            isReal(definition.mateShift, SHIFT_BOUNDS);
        }

        if (definition.gearType == GearType.CYCLOID || definition.gearType == GearType.CYCLOID_RACK)
        {
            annotation { "Name" : "Inner roller diameter / module", "Default" : 7.5 }
            isReal(definition.innerFactor, { (unitless) : [1, 7.5, 200] } as RealBoundSpec);
            annotation { "Name" : "Outer roller diameter / module", "Default" : 7.5 }
            isReal(definition.outerFactor, { (unitless) : [1, 7.5, 200] } as RealBoundSpec);
        }

        if (definition.gearType == GearType.BEVEL)
        {
            annotation { "Name" : "Pitch angle" }
            isAngle(definition.pitchAngle, { (degree) : [5, 45, 85] } as AngleBoundSpec);
        }

        if (definition.gearType == GearType.BEVEL_SET)
        {
            annotation { "Name" : "Pinion teeth", "Description" : "The pinion axis is the location Z axis." }
            isInteger(definition.bevelPinionTeeth, TEETH_BOUNDS);
            annotation { "Name" : "Gear teeth", "Description" : "The gear axis is swung from Z toward X by the shaft angle." }
            isInteger(definition.bevelGearTeeth, TEETH_BOUNDS);
            annotation { "Name" : "Shaft angle", "Description" : "Angle between the two axes." }
            isAngle(definition.shaftAngle, { (degree) : [20, 90, 160] } as AngleBoundSpec);
        }

        if (definition.gearType == GearType.CROWN)
        {
            annotation { "Name" : "Mating teeth" }
            isInteger(definition.otherTeeth, { (unitless) : [4, 20, 300] } as IntegerBoundSpec);
            annotation { "Name" : "Cutter stations" }
            isInteger(definition.cutterStations, { (unitless) : [2, 4, 8] } as IntegerBoundSpec);
        }

        if (definition.gearType == GearType.WORM)
        {
            annotation { "Name" : "Worm pitch diameter" }
            isLength(definition.wormDiameter, { (millimeter) : [1, 12, 200] } as LengthBoundSpec);
        }

        if (definition.gearType == GearType.WORM_WHEEL)
        {
            annotation { "Name" : "Standard worm tooth proportions", "Default" : true,
                "Description" : "Normal-module axial flanks and full-depth teeth. Includes wheel root clearance. Turn off for the earlier OpenSCAD worm profile." }
            definition.standardWorm is boolean;
            annotation { "Name" : "Curved wheel outside", "Default" : true }
            definition.curvedWheel is boolean;
            if (definition.curvedWheel)
            {
                annotation { "Name" : "Specify wheel rim diameter", "Default" : false,
                    "Description" : "Leave off for automatic sizing. Enable to specify an outside diameter for a space constraint or a replacement wheel." }
                definition.customWheelRim is boolean;
                if (definition.customWheelRim)
                {
                    annotation { "Name" : "Wheel rim diameter", "Description" : "Maximum outside diameter at the rim. The center throat stays smaller. A narrow wheel may not reach this diameter." }
                    isLength(definition.wheelRimDiameter, { (millimeter) : [1, 12, 1000] } as LengthBoundSpec);
                }
            }
            annotation { "Name" : "Wheel backlash", "Description" : "Total circumferential free travel at the wheel pitch circle with the worm held fixed. Split equally between the two wheel flanks." }
            isLength(definition.wheelBacklash, { (millimeter) : [0, 0, 100] } as LengthBoundSpec);
            annotation { "Name" : "Wheel profile shift coefficient", "Description" : "Normal profile shift of the wheel, in multiples of Module. Positive values increase the generating center distance and blank radius for a fixed worm diameter. With Axis distance fixed, the worm diameter is recalculated. Zero preserves the unshifted geometry." }
            isReal(definition.wheelShift, SHIFT_BOUNDS);
            annotation { "Name" : "Size by", "UIHint" : UIHint.HORIZONTAL_ENUM }
            definition.wormSetSize is WormSetSize;
            if (definition.wormSetSize == WormSetSize.PITCH_DIAMETER)
            {
                annotation { "Name" : "Worm pitch diameter" }
                isLength(definition.setWormDiameter, { (millimeter) : [1, 12, 200] } as LengthBoundSpec);
            }
            else
            {
                annotation { "Name" : "Axis distance" }
                isLength(definition.axisDistance, { (millimeter) : [2, 16, 500] } as LengthBoundSpec);
            }
        }

        if (definition.gearType == GearType.WORM || definition.gearType == GearType.WORM_WHEEL)
        {
            annotation { "Name" : "Left handed" }
            definition.reversePitch is boolean;
        }

        if (definition.gearType == GearType.LANTERN)
        {
            annotation { "Name" : "Pin radius" }
            isLength(definition.boltRadius, { (millimeter) : [0.1, 1, 20] } as LengthBoundSpec);
        }

        if (definition.gearType == GearType.HYPOCYCLOID)
        {
            annotation { "Name" : "Pin circle radius" }
            isLength(definition.pinRadius, { (millimeter) : [5, 66, 500] } as LengthBoundSpec);
            annotation { "Name" : "Roller diameter" }
            isLength(definition.rollerDiameter, { (millimeter) : [0.2, 3, 50] } as LengthBoundSpec);
            annotation { "Name" : "Eccentricity" }
            isLength(definition.eccentricity, { (millimeter) : [0.05, 1.5, 30] } as LengthBoundSpec);
            annotation { "Name" : "Cam teeth" }
            isInteger(definition.camTeeth, { (unitless) : [3, 42, 120] } as IntegerBoundSpec);
            annotation { "Name" : "Segments per lobe" }
            isInteger(definition.segments, { (unitless) : [8, 42, 90] } as IntegerBoundSpec);
            annotation { "Name" : "Pressure angle limit" }
            isAngle(definition.pressureLimit, { (degree) : [10, 50, 80] } as AngleBoundSpec);
            annotation { "Name" : "Limit offset" }
            isLength(definition.limitOffset, { (millimeter) : [0, 0.01, 2] } as LengthBoundSpec);
            annotation { "Name" : "Center hole diameter" }
            isLength(definition.holeDiameter, { (millimeter) : [0, 60, 400] } as LengthBoundSpec);
            annotation { "Name" : "Disk thickness" }
            isLength(definition.diskHeight, WIDTH_BOUNDS);
            annotation { "Name" : "Second disk" }
            definition.secondDisk is boolean;
            annotation { "Name" : "Show pins" }
            definition.showPins is boolean;
            if (definition.showPins)
            {
                annotation { "Name" : "Pin height" }
                isLength(definition.pinHeight, WIDTH_BOUNDS);
            }
        }

        if (definition.gearType == GearType.PLANETARY)
        {
            annotation { "Name" : "Sun teeth" }
            isInteger(definition.sunTeeth, { (unitless) : [6, 18, 200] } as IntegerBoundSpec);
            annotation { "Name" : "Planet teeth" }
            isInteger(definition.planetTeeth, { (unitless) : [6, 24, 200] } as IntegerBoundSpec);
            annotation { "Name" : "Ring teeth (0 = sun + 2 x planet)" }
            isInteger(definition.ringTeeth, { (unitless) : [0, 0, 300] } as IntegerBoundSpec);
            annotation { "Name" : "Planets" }
            isInteger(definition.planetCount, { (unitless) : [1, 3, 8] } as IntegerBoundSpec);
            annotation { "Name" : "Carrier angle" }
            isAngle(definition.carrierAngle, { (degree) : [-360, 0, 360] } as AngleBoundSpec);
            planetaryRootParameters(definition);
            annotation { "Name" : "Match center distance" }
            definition.matchCenters is boolean;
            if (!definition.matchCenters)
            {
                annotation { "Name" : "Sun profile shift" }
                isReal(definition.sunShift, PLANET_SHIFT_BOUNDS);
                annotation { "Name" : "Planet profile shift" }
                isReal(definition.planetShift, PLANET_SHIFT_BOUNDS);
                annotation { "Name" : "Ring profile shift" }
                isReal(definition.ringShift, PLANET_SHIFT_BOUNDS);
            }
        }

        if (definition.gearType != GearType.RACK && definition.gearType != GearType.CYCLOID_RACK && definition.gearType != GearType.HYPOCYCLOID && definition.gearType != GearType.PLANETARY)
        {
            annotation { "Name" : "Axle hole" }
            definition.axleHole is boolean;
            if (definition.axleHole)
            {
                annotation { "Name" : "Axle diameter" }
                isLength(definition.axleDiameter, { (millimeter) : [0.2, 6, 400] } as LengthBoundSpec);
            }
        }

        if (definition.gearType == GearType.INTERNAL || definition.gearType == GearType.PLANETARY)
            ringChamferParameters(definition);

        if (definition.gearType == GearType.EXTERNAL)
        {
            annotation { "Name" : "End chamfers", "Default" : false, "Description" : "45-degree chamfers at the two physical ends. Set a size to zero to leave that rim sharp." }
            definition.endChamfers is boolean;
            if (definition.endChamfers)
            {
                annotation { "Name" : "Location end outside chamfer" }
                isLength(definition.nearTipChamfer, END_CHAMFER_BOUNDS);
                annotation { "Name" : "Far end outside chamfer", "Description" : "At the shaft end when tooth runout is enabled." }
                isLength(definition.farTipChamfer, END_CHAMFER_BOUNDS);
                if (definition.axleHole)
                {
                    annotation { "Name" : "Location end bore chamfer" }
                    isLength(definition.nearBoreChamfer, END_CHAMFER_BOUNDS);
                    annotation { "Name" : "Far end bore chamfer" }
                    isLength(definition.farBoreChamfer, END_CHAMFER_BOUNDS);
                }
            }
        }
    }
    {
        const place = placeOf(context, definition.location);
        const zSign = definition.flip ? -1 : 1;
        const prefix = definition.varPrefix;

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL)
        {
            buildInvoluteGear(context, id, definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.RACK)
        {
            buildInvoluteRack(context, id, definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.CYCLOID)
        {
            buildCycloidGear(context, id, definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.CYCLOID_RACK)
        {
            buildCycloidRack(context, id, definition, place, zSign);
        }
        else if (definition.gearType == GearType.BEVEL)
        {
            buildBevelGear(context, id, definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.BEVEL_SET)
        {
            buildBevelSet(context, id + "bv", definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.CROWN)
        {
            buildCrown(context, id, definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.WORM)
        {
            buildWorm(context, id + "worm", definition, place, zSign, prefix, mm(definition.height), mm(definition.wormDiameter));
        }
        else if (definition.gearType == GearType.WORM_WHEEL)
        {
            buildWormWheel(context, id + "ww", definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.TIMING)
        {
            buildTimingPulley(context, id, definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.LANTERN)
        {
            buildLanternGear(context, id, definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.HYPOCYCLOID)
        {
            buildHypocycloid(context, id, definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.PLANETARY)
        {
            buildPlanetary(context, id + "planetary", definition, place, zSign);
        }
        else if (definition.gearType == GearType.RACK_PINION)
        {
            buildRackPinion(context, id + "rp", definition, place, zSign, prefix);
        }
    });

export function gearEditLogic(context is Context, id is Id, oldDefinition is map, definition is map,
                             isCreating is boolean, specifiedParameters is map) returns map
{
    if (definition.gearType == GearType.PLANETARY)
        return planetaryEditLogic(context, id, oldDefinition, definition, isCreating, specifiedParameters);

    if (!isCreating || (definition.gearType != GearType.EXTERNAL && definition.gearType != GearType.RACK_PINION))
        return definition;

    const straightTeeth = definition.helixAngle == 0 * degree;
    if (specifiedParameters.undercut != true)
        definition.undercut = straightTeeth;
    if (specifiedParameters.cutterTipCoefficient != true)
        definition.cutterTipCoefficient = straightTeeth ? DEFAULT_SPUR_CUTTER_TIP_COEFFICIENT : 0;
    return definition;
}
