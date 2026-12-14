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

**`CurveEditor` is the only `CCurve` editor.** Callers wrap a unique `ImGui::PushID`, pass a stable `id`, honor the preset combo flag, and treat the `bool` return as “bump / dirty”. Do not edit curves with ImPlot or a private draw-list widget. ImPlot (wired in **rigImGui**) is for histograms and other data plots only - see [rigImGui](../rigImGui/README.md#curves-vs-plots).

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
cmake --build examples/vector/build --target example-vector
./examples/vector/build/bin/example-vector
```

## Style

Format first-party `src/` and `examples/` with clang-format before commit (never `third_party/`).

```bash
./tools/format.sh
./tools/install-hooks.sh    # once per clone - pre-commit formats staged C/C++
```

Hooks only look for `clang-format` on PATH and warn, without formatting, when it is missing. Put it on PATH:

- **Windows:** install [LLVM](https://github.com/llvm/llvm-project/releases) (enable "Add LLVM to the system PATH"), or `winget install LLVM.LLVM`, then open a new shell. Confirm: `clang-format --version`.
- **macOS:** `brew install clang-format`
- **Linux:** `sudo apt install clang-format`

From a RigKit host checkout, `./tools/install-hooks.sh` wires every pack repo. Full policy: [RigKit packs Style](https://github.com/rigkid/RigKit/blob/main/packs/README.md#style).

[API/docs](https://rigkid.github.io/rigVectorEditor/)
