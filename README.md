# mtilt

Automatic orientation and breakaway support generation for FDM printing of [decad](https://github.com/lestrrat-3d/decad)
bodies.

mtilt (mesh-tilt) takes a solid `*decad.Body`, picks an orientation for printing on a single-material FDM printer,
and builds separate support pillars as decad bodies in the same document: round pillars standing on the build
plate under the part's overhangs. You export the moved model and the supports with decad's exporters and import
them into a slicer.

> **Prototype.** The API, the report layout and the algorithms will change. Every support layout mtilt builds has
> passed mtilt's and decad's geometric checks and nothing else. No support from mtilt has been printed, sliced or
> tested for breakaway behavior. The example profile is illustrative and uncalibrated.

## What it looks like

Each image shows a test part as given (left) and as mtilt prepared it (right): the model in blue, the supports in
gold, on the build plate. `cd _gallery && go run .` regenerates them.

The nail stands 104 mm tall on a small flange. Standing up, every layer line crosses its length, so mtilt lays it
down; within the 15 degree tilt limit, a 5 degree tilt needs the fewest supports (47).

![A nail standing on its flange, then lying almost flat on 47 gold pillars](docs/images/nail.png)

The oblique cuboid is turned onto its largest face and needs no supports.

![A tilted box, then the same box flat on the plate](docs/images/oblique-cuboid.png)

The channel plate is 8 mm thick, with a channel under one end. Standing on its 60 mm edge it would need no
supports; as a plate it stays flat (`MaxPlateTiltDeg`), and 62 pillars hold up the channel's ceiling.

![A flat plate with a channel underneath, then the same plate flat with gold pillars in the channel](docs/images/channel-plate.png)

The square stick is laid down.

![A stick standing on its end, then lying flat](docs/images/stick.png)

The mounting bracket is a 4 mm plate with a boss and a hook along one edge. As a plate it lies flat, and the search
keeps the side it was given: upside down it would rest on the hook's lip with the whole plate above the bed. 46
pillars hold the hook's arm where it reaches 12 mm past the plate's edge.

![A flat plate with a boss and an edge hook, then the same plate with gold pillars under the hook's arm](docs/images/bracket.png)

The bridge-ledge part is a plate with a deck along one edge. The deck spans 8 mm from the plate's edge to a leg,
then reaches 18 mm past the leg. The span is under `max_bridge_mm`, so it gets no pillars; 61 pillars hold the
ledge past the leg.

![A plate with a deck over a narrow gap and a ledge, then gold pillars under the ledge only](docs/images/bridge-ledge.png)

The ⊐-shaped housing has its top over its base, so no straight pillar reaches the top's underside. Its mounting
plate stands 2 mm proud of the back and both sides, and its top reaches 2 mm past the base: on its back, a side or
its front, a face would hang 2 mm over the bed, too low for any pillar. The search keeps it upright, and 25
branches and 13 trees stand beside the base and lean in under the top: 54 tips on 38 bodies.

![A C-shaped housing, then gold branches and trees that lean in from beside its base under its top](docs/images/housing.png)

## What it does now

- Takes one connected solid decad body (millimeters, +Z up, plate at Z = 0). It refuses a body that is not a
  solid or has more than one lump.
- Tessellates the body with decad (chord tolerance 0.01 mm by default) and plans on that mesh. The planning adds
  decad's proven tessellation bound to every gap and clearance it checks.
- Puts strength first. FDM parts are weakest across layer lines, so for a part with a long axis, mtilt never picks
  an orientation that tilts that axis more than 15 degrees (`MaxLongAxisTiltDeg`) from the plate. A plate
  (thickness under 0.2 of its width) is printed lying flat: its normal stays within 15 degrees of vertical
  (`MaxPlateTiltDeg`), even when standing it on edge would need less support.
- Searches inside those limits for the orientation with the least support. It estimates support volume and contact
  area for about 2,000 directions spread over the sphere plus every large flat face put down, refines the 8 best,
  and plans real supports for each. Among the plans within 5% of the cheapest (`SupportBand`), it drops those with
  under 75% of the largest first layer, and keeps the cheapest of the rest. Neither number is calibrated by a
  print. Each candidate's `selection_note` says why it was or was not chosen. A direction must also leave at
  least `min_first_layer_area_mm2` on the first layer, so the part does not balance on an edge, and, when the profile
  has a `build_volume`, leave the part no taller than the volume. Each pillar is a base disc, a shaft and a tip
  that narrows to a small contact, and stops `top_contact_gap_mm` below the surface it holds.
- Leaves short spans between two walls unsupported (up to `max_bridge_mm`, 10 mm in the example profile), because
  the printer draws them in the air, and leaves points that sit on top of a wall to that wall.
- For the selected candidate only, adds the moved model (`PlacedCopy`; the input stays live) and one revolved
  pillar body per support to the input's document. It then runs decad's `Verify`, requires that none of these
  bodies interfere and that each is a valid solid, and re-checks the pillars on their tessellations.
- Reaches an overhang above another part of the model with a **branch**: a support whose foot stands beside that
  part on the plate and which leans in, at most `max_branch_lean_deg` (40 degrees in the example profile), to the
  overhang. Nearby branches merge into a shared trunk, so one body (a tree) holds several tips; each tree is one
  decad body, and trunks wide enough get a sealed bore so they print hollow.
- Fails with a reason, and adds no bodies, when no candidate can be supported. If decad's final check fails after
  the bodies were built, mtilt removes them from the document again.
- Counts, for every candidate, the demand samples that a straight pillar from the plate cannot reach
  (`occlusion`). Branches can still cover those samples, so the count does not predict whether planning fails, and
  it does not change which orientation is chosen.

The full scope, algorithms and limits are in [docs/design.md](docs/design.md). Planned work is in
[docs/roadmap.md](docs/roadmap.md).

## Usage

```
go get github.com/lestrrat-3d/mtilt
```

mtilt needs Go 1.26.8 or later, and no C compiler.

The executable examples are the usage documentation; `go test ./examples/` runs them and checks their output.

- [`examples/mtilt_prepare_example_test.go`](examples/mtilt_prepare_example_test.go) builds a wall hook's
  mounting plate, lets mtilt choose the orientation with the default options (it lies flat as drawn, and 46
  pillars hold the hook's arm past the plate's edge), and writes the model and every pillar as STL with
  `decad/export`.
- [`examples/mtilt_strength_example_test.go`](examples/mtilt_strength_example_test.go) gives mtilt a round rod
  standing on its end and shows it laid down, because standing breaks the tilt limit.

`mtilt.Prepare` returns a `Result` with the moved model, the support bodies, the rigid transform, and a `Report`
that encodes to JSON. The report records the input's readings, the transform and its inverse, the effective
profile, every candidate's metrics, score terms and support outcome, the selected candidate, each support's
position, every validation check, the properties mtilt did not check, warnings, and whether a search limit was
reached. `mtilt.Analyze` runs the same search without planning supports or adding bodies.

## Importing into a slicer

mtilt has not been tested with any slicer. To keep the parts where mtilt put them:

1. Export the model and every support (for example with `decad/export.STL` or `decad/export.ThreeMF`) and import
   them together, as parts of one object, so the slicer keeps their relative positions instead of centering or
   dropping each file on the plate by itself. How to do that differs between slicers.
2. Check that the pillars sit under the overhangs, with a visible gap between each pillar's top and the part.
3. Turn off the slicer's own support generation for this object.
4. Print the support parts hollow. mtilt writes every support as a solid body, and the slicer decides what fills it.
   Give the support parts their own settings: 0% infill, 1 perimeter, and no top or bottom solid layers. Today's
   pillars are 2 mm across, so with a 0.45 mm extrusion width they print nearly solid from their perimeters anyway;
   the settings matter for the 3 mm bases and for wider supports.
5. Inspect the sliced preview layer by layer: the top gap, the pillar tips and the bases.

[docs/validation.md](docs/validation.md) has the full procedure, including a small calibration print.

## Development

```
go test ./...                          # unit, pipeline and example tests
go vet ./...
golangci-lint run                      # config in .golangci.yml
cd _gallery && go run .                # regenerate docs/images
```

## License

This software, including its source code, is licensed under the
[PolyForm Noncommercial License 1.0.0](LICENSE).

Commercial use, including internal business use, requires a separate commercial license from the copyright holder,
unless the PolyForm Noncommercial License permits it.

Downloading, installing, or copying the software free of charge does not grant permission for commercial use.

To obtain a commercial license, contact the author on Bluesky:
[@lestrrat.bsky.social](https://bsky.app/profile/lestrrat.bsky.social).
