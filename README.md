# Gear Workbench for Onshape

Generate parametric gears and matched gear sets in an Onshape Part Studio. One FeatureScript file adds two toolbar features.

- **Gear** creates external and internal involute gears with straight or helical teeth, racks and pinions, bevel gears, worm sets, and GT/HTD timing pulleys. It also includes crown, cycloid, lantern, hypocycloid, and planetary options.
- **Planetary gear** creates a sun, planets, and an internal ring together. It reports the contact ratio for each mesh.

## Install

1. Open [gear.fs](gear.fs) on GitHub and copy the raw file contents.
2. In your Onshape document, add a **Feature Studio**, replace its contents with the copied code, and click **Commit**.
3. In a **Part Studio**, open **Add custom features**, select your Feature Studio, and add **Gear** or **Planetary gear** to the toolbar.

## Install the separate bearing wave spring

Create a separate **Feature Studio** and replace its entire contents with [wave_spring.fs](wave_spring.fs). Click **Commit**, then use **Add custom features** in a Part Studio to add **Bearing wave spring**. It works independently of `gear.fs`.

Select a **Location** mate connector at the center of the bearing seat with +Z pointing toward the spring, or leave it empty for the world origin. Enter **Inside diameter**, **Outside diameter**, **Free height** and **Thickness**. Free height is the total uncompressed height from the seat to the highest crest. Thickness is the strip gauge and must be smaller than free height. The defaults are 20 mm ID, 26 mm OD, 0.9 mm free height and 0.3 mm thickness. The spring has three waves.

## Create a spur gear

Choose **Gear** → **External involute**. For a first example, set **Module** to 1 mm, **Number of teeth** to 20, **Face width** to 5 mm, and **Helix angle** to 0°. Under **Tooth root**, the default rack cutter has a tip radius of 0.38 times the module (0.38 mm in this example). Set the coefficient to match your cutter, then accept the feature.

Use **Offset distance** to move the gear along the **Location** connector’s Z axis. Leave **Location** empty to use world Z. For example, enter **−2.5 mm** to center this 5 mm gear on the starting plane with **Opposite direction** off.

To add a second identical gear, set **Mating teeth** on the first gear to 20. Select the resulting offset mate connector as the second gear’s **Location**. Leave the second offset at 0 mm and rotate the second gear 9° about its own axis to align its teeth with the gaps on the first gear.

For wheel sizing, planetary setup, source builds, and validation results, see the [technical reference](docs/technical-reference.md).

## License and credits

The workbench derives from [FreeCAD Gear](https://github.com/looooo/freecad.gears) and uses the [GPL-3.0-or-later license](LICENSE).

The standalone worm and optional legacy worm-set profile follow Dr Jörg Janssen’s `Getriebe.scad` v2.3. The upstream OpenSCAD library credits janssen86 and specifies CC BY-NC-SA. [Gears Library for OpenSCAD](https://www.thingiverse.com/thing:1604369)
