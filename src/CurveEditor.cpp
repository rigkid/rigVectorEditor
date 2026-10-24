#include "CurveEditor.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace rigkit {
namespace vector_edit {
namespace {

enum class DragKind : int { None = 0, Anchor = 1, In = 2, Out = 3 };

ImVec2 toScreen(ImVec2 p0, ImVec2 sz, glm::vec2 uv) {
	return ImVec2(p0.x + uv.x * sz.x, p0.y + sz.y - uv.y * sz.y);
}

glm::vec2 toCurve(ImVec2 p0, ImVec2 sz, ImVec2 scr) {
	const float x = sz.x > 1.f ? (scr.x - p0.x) / sz.x : 0.f;
	const float y = sz.y > 1.f ? (p0.y + sz.y - scr.y) / sz.y : 0.f;
	return {x, y};
}

float dist2(ImVec2 a, ImVec2 b) {
	const float dx = a.x - b.x;
	const float dy = a.y - b.y;
	return dx * dx + dy * dy;
}

// Re-applies the preset even when it is already selected, and still takes MIDI.
bool presetCombo(ecs::CCurve& curve) {
	int preset = static_cast<int>(curve.preset);
	const int count = ecs::CCurve::kPresetCount;
	if (preset < 0 || preset >= count) {
		preset = static_cast<int>(ecs::CCurve::Preset::Custom);
	}
	const char* preview = ecs::CCurve::kPresetNames[preset];
	const ImGuiID comboId = ImGui::GetID("Preset");
	if (!ImGui::BeginCombo("Preset", preview)) {
		if (ImGui::GetItemID() != comboId) {
			return false;
		}
		const int mn = 0;
		const int mx = count > 0 ? count - 1 : 0;
		ImGuiWidgetValueCallback callback = ImGui::GetWidgetValueCallback();
		bool midi = false;
		if (callback) {
			ImGuiWidgetValueCallbackData data = {};
			data.Phase = ImGuiWidgetValueCallbackPhase_BeforeSubmit;
			data.Label = "Preset";
			data.DataType = ImGuiDataType_S32;
			data.Value = &preset;
			data.ValueMin = &mn;
			data.ValueMax = &mx;
			data.ID = comboId;
			data.UserData = ImGui::GetWidgetValueCallbackUserData();
			midi = callback(&data);
			data.Phase = ImGuiWidgetValueCallbackPhase_AfterSubmit;
			callback(&data);
		}
		if (!midi) {
			return false;
		}
		preset = std::clamp(preset, mn, mx);
		curve::applyPreset(curve, static_cast<ecs::CCurve::Preset>(preset));
		return true;
	}
	bool changed = false;
	for (int i = 0; i < count; ++i) {
		const bool selected = i == preset;
		if (ImGui::Selectable(ecs::CCurve::kPresetNames[i], selected)) {
			curve::applyPreset(curve, static_cast<ecs::CCurve::Preset>(i));
			changed = true;
		}
		if (selected) {
			ImGui::SetItemDefaultFocus();
		}
	}
	ImGui::EndCombo();
	return changed;
}

void catmullHandlesAt(ecs::CCurve& curve, size_t i) {
	const auto& pts = curve.points;
	const size_t n = pts.size();
	if (i >= n || n < 2) {
		return;
	}
	float sl = 0.f;
	if (i == 0) {
		const float dx = std::max(1e-6f, pts[1].x - pts[0].x);
		sl = (pts[1].y - pts[0].y) / dx;
	} else if (i + 1 == n) {
		const float dx = std::max(1e-6f, pts[n - 1].x - pts[n - 2].x);
		sl = (pts[n - 1].y - pts[n - 2].y) / dx;
	} else {
		const float dx = std::max(1e-6f, pts[i + 1].x - pts[i - 1].x);
		sl = (pts[i + 1].y - pts[i - 1].y) / dx;
	}
	if (i > 0) {
		const float dx = pts[i].x - pts[i - 1].x;
		curve.handles[i].in = {-dx / 3.f, sl * (-dx / 3.f)};
	}
	if (i + 1 < n) {
		const float dx = pts[i + 1].x - pts[i].x;
		curve.handles[i].out = {dx / 3.f, sl * (dx / 3.f)};
	}
}

} // namespace

bool CurveEditor(const char* id, ecs::CCurve& curve, const ImVec2& size, bool showPresetCombo) {
	ImGui::PushID(id);
	bool changed = false;

	if (showPresetCombo) {
		if (presetCombo(curve)) {
			changed = true;
		}
		int interp = static_cast<int>(curve.interp);
		if (ImGui::Combo("Interp", &interp, ecs::CCurve::kInterpNames, ecs::CCurve::kInterpCount)) {
			curve.interp = static_cast<ecs::CCurve::Interp>(interp);
			if (curve.interp == ecs::CCurve::Interp::Bezier) {
				curve::toBezier(curve);
			}
			changed = true;
		}
	}

	curve::ensureValid(curve);

	ImVec2 editSize = size;
	if (editSize.x <= 0.f) {
		editSize.x = ImGui::GetContentRegionAvail().x;
	}
	if (editSize.y <= 0.f) {
		editSize.y = 140.f;
	}

	ImGui::InvisibleButton("##curve", editSize);
	const ImVec2 p0 = ImGui::GetItemRectMin();
	const ImVec2 p1 = ImGui::GetItemRectMax();
	const ImVec2 sz(p1.x - p0.x, p1.y - p0.y);
	const bool hovered = ImGui::IsItemHovered();
	const bool active = ImGui::IsItemActive();
	const ImVec2 mouse = ImGui::GetIO().MousePos;
	const bool bezier = curve.interp == ecs::CCurve::Interp::Bezier;
	constexpr float kHit = 8.f;
	const float hit2 = kHit * kHit;

	ImDrawList* dl = ImGui::GetWindowDrawList();
	dl->AddRectFilled(p0, p1, IM_COL32(32, 32, 32, 255));
	const ImU32 gridCol = IM_COL32(70, 70, 70, 255);
	for (int g = 1; g < 4; ++g) {
		const float u = g / 4.f;
		dl->AddLine(ImVec2(p0.x + u * sz.x, p0.y), ImVec2(p0.x + u * sz.x, p1.y), gridCol);
		dl->AddLine(ImVec2(p0.x, p1.y - u * sz.y), ImVec2(p1.x, p1.y - u * sz.y), gridCol);
	}
	dl->AddRect(p0, p1, IM_COL32(90, 90, 90, 255));

	ImVec2 prev = toScreen(p0, sz, {0.f, curve::eval(curve, 0.f)});
	for (int i = 1; i <= 64; ++i) {
		const float t = i / 64.f;
		const ImVec2 cur = toScreen(p0, sz, {t, curve::eval(curve, t)});
		dl->AddLine(prev, cur, IM_COL32(110, 193, 255, 255), 1.5f);
		prev = cur;
	}

	if (bezier) {
		const ImU32 handleCol = IM_COL32(220, 180, 80, 255);
		for (size_t i = 0; i < curve.points.size(); ++i) {
			const ImVec2 a = toScreen(p0, sz, curve.points[i]);
			if (i > 0) {
				const ImVec2 hin = toScreen(p0, sz, curve.points[i] + curve.handles[i].in);
				dl->AddLine(a, hin, handleCol);
				dl->AddCircleFilled(hin, 4.f, handleCol);
			}
			if (i + 1 < curve.points.size()) {
				const ImVec2 hout = toScreen(p0, sz, curve.points[i] + curve.handles[i].out);
				dl->AddLine(a, hout, handleCol);
				dl->AddCircleFilled(hout, 4.f, handleCol);
			}
		}
	}
	for (const auto& pt : curve.points) {
		const ImVec2 a = toScreen(p0, sz, pt);
		dl->AddRectFilled(ImVec2(a.x - 4.f, a.y - 4.f), ImVec2(a.x + 4.f, a.y + 4.f),
						  IM_COL32(110, 193, 255, 255));
	}

	ImGuiStorage* store = ImGui::GetStateStorage();
	const ImGuiID sid = ImGui::GetID("##drag");
	int kind = store->GetInt(sid, 0);
	int idx = store->GetInt(sid + 1, -1);

	if (hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left) &&
		!ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
		kind = 0;
		idx = -1;
		if (bezier) {
			for (size_t i = 0; i < curve.points.size(); ++i) {
				if (i > 0 &&
					dist2(mouse, toScreen(p0, sz, curve.points[i] + curve.handles[i].in)) <= hit2) {
					kind = static_cast<int>(DragKind::In);
					idx = static_cast<int>(i);
					break;
				}
				if (i + 1 < curve.points.size() &&
					dist2(mouse, toScreen(p0, sz, curve.points[i] + curve.handles[i].out)) <=
						hit2) {
					kind = static_cast<int>(DragKind::Out);
					idx = static_cast<int>(i);
					break;
				}
			}
		}
		if (kind == 0) {
			for (size_t i = 0; i < curve.points.size(); ++i) {
				if (dist2(mouse, toScreen(p0, sz, curve.points[i])) <= hit2) {
					kind = static_cast<int>(DragKind::Anchor);
					idx = static_cast<int>(i);
					break;
				}
			}
		}
		store->SetInt(sid, kind);
		store->SetInt(sid + 1, idx);
	}

	if (active && kind != 0 && idx >= 0 && idx < static_cast<int>(curve.points.size())) {
		glm::vec2 uv = toCurve(p0, sz, mouse);
		if (kind == static_cast<int>(DragKind::Anchor)) {
			uv.x = std::clamp(uv.x, 0.f, 1.f);
			uv.y = std::clamp(uv.y, 0.f, 1.f);
			if (idx == 0) {
				uv.x = 0.f;
			} else if (idx == static_cast<int>(curve.points.size()) - 1) {
				uv.x = 1.f;
			} else {
				const float lo = curve.points[static_cast<size_t>(idx) - 1].x + 1e-3f;
				const float hi = curve.points[static_cast<size_t>(idx) + 1].x - 1e-3f;
				uv.x = std::clamp(uv.x, lo, std::max(lo, hi));
			}
			curve.points[static_cast<size_t>(idx)] = uv;
		} else {
			const glm::vec2 off = uv - curve.points[static_cast<size_t>(idx)];
			auto& h = curve.handles[static_cast<size_t>(idx)];
			const bool mirror = !ImGui::GetIO().KeyShift;
			if (kind == static_cast<int>(DragKind::In)) {
				h.in = off;
				if (mirror) {
					const float lenIn = glm::length(off);
					if (lenIn > 1e-6f) {
						const float lenOut = std::max(1e-6f, glm::length(h.out));
						h.out = (-off / lenIn) * lenOut;
					}
				}
			} else {
				h.out = off;
				if (mirror) {
					const float lenOut = glm::length(off);
					if (lenOut > 1e-6f) {
						const float lenIn = std::max(1e-6f, glm::length(h.in));
						h.in = (-off / lenOut) * lenIn;
					}
				}
			}
		}
		curve.preset = ecs::CCurve::Preset::Custom;
		curve::ensureValid(curve);
		changed = true;
	}

	if (!ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
		store->SetInt(sid, 0);
		store->SetInt(sid + 1, -1);
	}

	if (hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Right)) {
		for (size_t i = 1; i + 1 < curve.points.size(); ++i) {
			if (dist2(mouse, toScreen(p0, sz, curve.points[i])) <= hit2) {
				curve.points.erase(curve.points.begin() + static_cast<std::ptrdiff_t>(i));
				if (i < curve.handles.size()) {
					curve.handles.erase(curve.handles.begin() + static_cast<std::ptrdiff_t>(i));
				}
				curve.preset = ecs::CCurve::Preset::Custom;
				curve::ensureValid(curve);
				changed = true;
				break;
			}
		}
	}

	if (hovered && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
		bool onAnchor = false;
		for (const auto& pt : curve.points) {
			if (dist2(mouse, toScreen(p0, sz, pt)) <= hit2) {
				onAnchor = true;
				break;
			}
		}
		if (!onAnchor) {
			glm::vec2 uv = toCurve(p0, sz, mouse);
			uv.x = std::clamp(uv.x, 0.02f, 0.98f);
			uv.y = std::clamp(uv.y, 0.f, 1.f);
			curve.points.push_back(uv);
			curve.handles.push_back({});
			curve.preset = ecs::CCurve::Preset::Custom;
			curve::ensureValid(curve);
			if (bezier) {
				size_t ni = 0;
				for (size_t i = 0; i < curve.points.size(); ++i) {
					if (std::fabs(curve.points[i].x - uv.x) < 1e-4f) {
						ni = i;
						break;
					}
				}
				catmullHandlesAt(curve, ni);
				curve::ensureValid(curve);
			}
			changed = true;
		}
	}

	ImGui::PopID();
	return changed;
}

} // namespace vector_edit
} // namespace rigkit
