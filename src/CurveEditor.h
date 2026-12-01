#pragma once

#include <imgui.h>
#include "CCurve.h"

namespace rigkit {
namespace vector_edit {

/** @brief Read-only curve drawn under the editable graph (e.g. R/G/B ghosts). */
struct CurveEditorOverlay {
	const ecs::CCurve* curve = nullptr;
	ImU32 color = IM_COL32(140, 140, 140, 160);
};

/**
 * @brief Unit-square editor for `rig.anim.curve` / `CCurve`.
 * @details Lives in **rigVectorEditor** so plot/pixel UIs share one editor.
 * Cubic Bezier is the editing path: drag promotes Linear/Smooth via
 * `curve::toBezier`, handles mirror unless Shift, double-click toggles
 * smooth/corner (`curve::toggleAnchorSmooth`). Optional preset combo above
 * the graph. Editing sets `preset` to Custom. Optional @p overlays are drawn
 * under the active curve (ghost RGB/CMYK) and are not editable.
 * @return true if the curve changed this frame.
 */
bool CurveEditor(const char* id, ecs::CCurve& curve, const ImVec2& size = ImVec2(-1.f, 140.f),
				 bool showPresetCombo = true, const CurveEditorOverlay* overlays = nullptr,
				 int overlayCount = 0);

} // namespace vector_edit
} // namespace rigkit
