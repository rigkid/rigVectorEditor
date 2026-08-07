# rigVectorEditor


![preview](examples/vector/img/preview.png)


CODE pack: mutate `CPaths` in place.

| Surface | Role |
|---------|------|
| `PathEditOps` | translate / delete / nudge, pickHit / moveHit, corner↔smooth, pen draw |
| `TextOutlineOps` | UTF-8 → filled outlines via **stb_truetype** |
| `PathBooleanOps` | Pathfinder Unite / MinusFront / Intersect / Exclude via **Clipper2** |
| `SoftMaskOps` | CPU soft-mask coverage helpers for preview |

Selection lives in **rigPlotComponent** (`CPathEditSelection`, including `pathIndices` multi-select).

## Smokes

- `bezier_edit_smoke`
- `text_outline_smoke` (needs `packs/rigImGui/fonts/Roboto-Regular.ttf`)
- `path_boolean_smoke`

## Third-party

See [NOTICE](NOTICE). Clipper2 is Boost-1.0; stb_truetype is public domain / MIT. Both compile only inside this STATIC pack — do not include Clipper/stb from core or `CPaths.h`.

## Deferred

Live text component, font catalog, SVG `<text>` import, curve-fit after boolean, Divide/Trim/Merge/Crop, FBO compositor masks.

## Hero

![preview](examples/vector/img/preview.png)


[vector](examples/vector/) — Seed a path, nudge it with PathEditOps, present the mesh.

```bash
cmake -S examples/vector -B examples/vector/build
cmake --build examples/vector/build --target vector
./examples/vector/build/bin/vector/vector
```

[API/docs](https://rigkid.github.io/rigVectorEditor/)
