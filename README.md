# rigVectorEditor


![preview](examples/vector/img/preview.png)


CODE pack: mutate `CPaths` in place.

| Surface | Role |
|---------|------|
| `PathEditOps` | translate / delete / nudge, pickHit / moveHit, corner / smooth, pen draw |
| `TextOutlineOps` | UTF-8 to filled outlines via **rigTrueType** |
| `PathBooleanOps` | Pathfinder Shape Modes + Divide / Trim / Merge / Crop / Outline / MinusBack via **Clipper2** |
| `PathAlignOps` | Align L/R/T/B/HCenter/VCenter + distribute H/V to a frame (selection or artboard) |
| `SoftMaskOps` | CPU soft-mask coverage helpers for preview |
| `CurveEditor` | Unit-square editor for `CCurve` / `rig.anim.curve` (linear / smooth / cubic Bezier; link target `rigVectorEditorCurve`) |

Selection lives in **rigPlotComponent** (`CPathEditSelection`, including `pathIndices` multi-select).

## Smokes

- `bezier_edit_smoke`
- `text_outline_smoke` (needs `packs/rigImGui/fonts/Roboto-Regular.ttf`)
- `path_boolean_smoke`
- `path_align_smoke`

## Third-party

See [NOTICE](NOTICE). Clipper2 is Boost-1.0 and compiles only inside this STATIC pack - do not include Clipper from core or `CPaths.h`. TrueType comes from **rigTrueType**.

## Deferred

Live text component, font catalog, SVG `<text>` import, curve-fit after boolean, FBO compositor masks.

## Hero

![preview](examples/vector/img/preview.png)


[vector](examples/vector/) - Seed a path, nudge it with PathEditOps, present the mesh.

```bash
cmake -S examples/vector -B examples/vector/build
cmake --build examples/vector/build --target vector
./examples/vector/build/bin/vector/vector
```

[API/docs](https://rigkid.github.io/rigVectorEditor/)
