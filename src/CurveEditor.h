#pragma once

#include "CCurve.h"

#include <imgui.h>

namespace rigkit {
namespace vector_edit {

/**
 * @brief Freehand ImCurveEdit widget for `rig.anim.curve` / `CCurve`.
 * @details Lives in **rigVectorEditor** so plot/pixel UIs share one editor.
 * Editing points sets `preset` to Custom. Optional preset combo above the graph.
 * @return true if the curve changed this frame.
 */
bool CurveEditor(const char* id, ecs::CCurve& curve, const ImVec2& size = ImVec2(-1.f, 140.f),
				 bool showPresetCombo = true);

} // namespace vector_edit
} // namespace rigkit
