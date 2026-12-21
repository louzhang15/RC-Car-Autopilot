# iPhone 15 bench prototype

## Try the vision demo

Open [the tracker](index.html) in a browser. The moving pink card is simulated. Select **Check a photo** to try a still image of a single bright pink card against a plain background. The phone estimates horizontal offset from the center of the frame. A centered card should read Centered. Move it left or right, then remove it and confirm No lock.

For live video on iPhone, serve this folder through a trusted HTTPS site and open it in Safari in landscape. Select **Use camera** and allow access. A plain HTTP address on a laptop's Wi-Fi network may only work for photos and simulation. No upload or remote inference is needed. Pause releases the camera.

Keep the car stationary. Other pink objects can trigger the tracker. It has no distance estimate, localization, obstacle detection, speed control or link to the car. Any future motor interface needs its own stop timeout and manual override.

## Fit the cradle

[SolidCraft source](../cad/iPhone15-cradle.sc) · [STEP](../cad/iPhone15-cradle.step) · [STL](../cad/iPhone15-cradle.stl)

- Check for 160 × 60 mm of clear deck space, room underneath for straps, steering and suspension travel, and payload capacity for a 171 g phone plus mount and hardware. The deck interface is provisional.
- Print base down at 100% in millimeters. Check the slicer preview for all eight openings. Test with a dummy before putting the phone in.
- The channel is 150 × 10 mm for a bare [iPhone 15](https://support.apple.com/en-us/111831). For a case, measure the actual edges and adjust span and gap in SolidCraft. Recheck slot clearance after resizing. The two raised seats leave space for side controls.
- Thread two soft 10 mm bands under the plate through the inner slot pairs, front to back. Provide clearance underneath with nonslip spacer strips. The outer 5 × 12 mm openings accept separate ties to the chassis. Keep ties clear of moving parts.
- Place the phone in landscape with the screen toward the tall rail and rear lenses high above the short lip. Add thin soft pads to take up play. Loop the bands over the phone, clear of buttons and lenses. Check retention over a soft surface, screen access, camera view and any pressure on controls before use. The end stops cover the charging port, so use the phone battery for the bench trial.

## First print and software checks

The [small gauge](../cad/fit-gauge.stl) tests channel thickness only. Print it flat with the same settings as the full cradle. Check the gap using calipers and your proposed soft pads before touching the phone. Do not force the phone into it. It cannot check buttons, camera clearance, deck strength or retention.

[Mission bench](mission.html) runs a separate simulated round trip. The map snapshot is synthetic. Select **Report** to download the run with its snapshot embedded. The demo needs browser storage and keeps ten runs.

**Save bench CSV** in the tracker pauses tracking and exports the last 4,096 samples including a final invalid frame. Opening another source starts a fresh log. Each log is for a new [receiver test session](../controller/README.md). Sequence numbering restarts at zero. The CSV contains no timing data and cannot reproduce real latency.
