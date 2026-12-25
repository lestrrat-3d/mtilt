# mtilt

Automatic orientation and breakaway support generation for FDM printing of [decad](https://github.com/lestrrat-3d/decad)
bodies.

mtilt (mesh-tilt) takes a solid `*decad.Body`, picks an orientation for printing on a single-material FDM printer,
and builds separate supports as decad bodies in the same document, all standing on the build plate: round pillars
under the part's overhangs, branches and trees that lean around the part, and blades across straight strips. You export the moved model and the supports with decad's exporters and import
them into a slicer.

> **Prototype.** The API, the report layout and the algorithms will change. Every support layout mtilt builds has
> passed mtilt's and decad's geometric checks and nothing else. No support from mtilt has been printed, sliced or
> tested for breakaway behavior. The example profile is illustrative and uncalibrated.

## What it looks like

Each image shows a test part as given (left) and as mtilt prepared it (right): the model in blue, the supports in
gold, on the build plate. `cd _gallery && go run .` regenerates them.

The nail stands 104 mm tall on a small flange. Standing up, every layer line crosses its length, so mtilt lays it
down; within the 15 degree tilt limit, a 5 degree tilt needs the least support. The stick's underside is then a
straight strip, so 10 blades hold it, with 9 mm bridges between them.

![A nail standing on its flange, then lying almost flat on 10 gold blades](docs/images/nail.png)

The oblique cuboid is turned onto its largest face and needs no supports.

![A tilted box, then the same box flat on the plate](docs/images/oblique-cuboid.png)

The square stick is laid down.

![A stick standing on its end, then lying flat](docs/images/stick.png)

The bracket and the bridge are kept upright (`KeepOrientation`) to show the pillars under an overhang and under a
span: 41 and 37 pillars.

![A bracket with its arm held up by gold pillars](docs/images/bracket-kept.png)

![A bridge with its span held up by gold pillars](docs/images/bridge-kept.png)

The ⊐-shaped part, kept upright, has an arm over its own base, so no straight pillar reaches the arm. Trees stand
beside the base and branch in under it: 39 tips on 24 bodies.

![A C-shaped part whose top arm is held by gold trees that branch in from beside its base](docs/images/occluded-kept.png)

The same bracket only 4 mm deep, kept upright, has an arm whose underside is a 30 x 4 mm strip. The post holds one
end; three blades across the arm leave spans of 9 mm, under the 10 mm `max_bridge_mm`.

![A narrow bracket whose arm is held by three gold blades](docs/images/narrow-bracket-kept.png)

## What it does now

- Takes one connected solid decad body (millimeters, +Z up, plate at Z = 0). It refuses a body that is not a
  solid or has more than one lump.
- Tessellates the body with decad (chord tolerance 0.01 mm by default) and plans on that mesh. The planning adds
  decad's proven tessellation bound to every gap and clearance it checks.
- Puts strength first. FDM parts are weakest across layer lines, so for a part with a long axis, mtilt never picks
  an orientation that tilts that axis more than 15 degrees (`MaxLongAxisTiltDeg`) from the plate.
- Searches inside that limit for the orientation with the least support. It estimates support volume and contact
  area for about 2,000 directions spread over the sphere plus every large flat face put down, refines the 8 best,
  plans real supports for each, and keeps the one whose planned pillars cost least. A direction must also leave at
  least `min_first_layer_area_mm2` on the first layer, so the part does not balance on an edge. Each pillar is a base
  disc, a shaft and a tip that narrows to a small contact, and stops `top_contact_gap_mm` below the surface it
  holds.
- Leaves short spans between two walls unsupported (up to `max_bridge_mm`, 10 mm in the example profile), because
  the printer draws them in the air, and leaves points that sit on top of a wall to that wall.
- For the selected candidate only, adds the moved model (`PlacedCopy`; the input stays live) and one body per
  support to the input's document. It then runs decad's `Verify`, requires that none of these
  bodies interfere and that each is a valid solid, and re-checks the pillars on their tessellations.
- Reaches an overhang above another part of the model with a **branch**: a support whose foot stands beside that
  part on the plate and which leans in, at most `max_branch_lean_deg` (40 degrees in the example profile), to the
  overhang. Nearby branches merge into a shared trunk, so one body (a tree) holds several tips; each tree is one
  decad body, and trunks wide enough get a sealed bore so they print hollow.
- Holds a long, narrow, flat strip of overhang (a rib or a narrow arm, at most two support spacings wide) with
  **blades**: thin walls across the strip, standing on the plate, at its free ends and every `max_bridge_mm` along
  it, so the slicer can bridge the spans between them. A strip where a blade does not fit gets pillars instead.
- Fails with a reason, and adds no bodies, when no candidate can be supported. If decad's final check fails after
  the bodies were built, mtilt removes them from the document again.

The full scope, algorithms and limits are in [docs/design.md](docs/design.md). Planned work is in
[docs/roadmap.md](docs/roadmap.md).

## Usage

```
go get github.com/lestrrat-3d/mtilt
```

mtilt needs Go 1.26.8 or later, and no C compiler.

The executable examples are the usage documentation; `go test ./examples/` runs them and checks their output.

- [`examples/mtilt_prepare_example_test.go`](examples/mtilt_prepare_example_test.go) builds a Γ-shaped bracket,
  keeps it upright so its arm needs 41 pillars, and writes the model and every pillar as STL with
  `decad/export`.
- [`examples/mtilt_blades_example_test.go`](examples/mtilt_blades_example_test.go) prepares the same bracket only
  4 mm deep and prints the three blades that hold its arm.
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
golangci-lint run                      # v2.12.2, config in .golangci.yml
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
