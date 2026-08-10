#include "CurveEditor.h"

#include "ImCurveEdit.h"
#include "imgui_internal.h"

#include <algorithm>
#include <vector>

namespace rigkit {
namespace vector_edit {
namespace {

/** @brief ImCurveEdit delegate bound to one `CCurve` (unit square). */
struct CurveDelegate : public ImCurveEdit::Delegate {
	explicit CurveDelegate(ecs::CCurve& c) : curve(c) { syncFromCurve(); }

	ecs::CCurve& curve;
	std::vector<ImVec2> pts;
	ImVec2 minV{0.f, 0.f};
	ImVec2 maxV{1.f, 1.f};
	bool dirty = false;

	void syncFromCurve() {
		curve::ensureValid(curve);
		pts.clear();
		pts.reserve(curve.points.size());
		for (const auto& p : curve.points) {
			pts.emplace_back(p.x, p.y);
		}
	}

	void syncToCurve() {
		curve.points.clear();
		curve.points.reserve(pts.size());
		for (const auto& p : pts) {
			curve.points.emplace_back(p.x, p.y);
		}
		curve.preset = ecs::CCurve::Preset::Custom;
		curve::ensureValid(curve);
		syncFromCurve();
		dirty = true;
	}

	size_t GetCurveCount() override { return 1; }

	ImCurveEdit::CurveType GetCurveType(size_t) const override {
		return curve.interp == ecs::CCurve::Interp::Linear ? ImCurveEdit::CurveLinear
														   : ImCurveEdit::CurveSmooth;
	}

	ImVec2& GetMin() override { return minV; }
	ImVec2& GetMax() override { return maxV; }

	size_t GetPointCount(size_t) override { return pts.size(); }

	uint32_t GetCurveColor(size_t) override { return 0xFF6EC1FF; }

	ImVec2* GetPoints(size_t) override { return pts.empty() ? nullptr : pts.data(); }

	int EditPoint(size_t, int pointIndex, ImVec2 value) override {
		if (pointIndex < 0 || pointIndex >= static_cast<int>(pts.size())) {
			return pointIndex;
		}
		value.x = std::clamp(value.x, 0.f, 1.f);
		value.y = std::clamp(value.y, 0.f, 1.f);
		// Keep endpoints pinned on x=0 / x=1.
		if (pointIndex == 0) {
			value.x = 0.f;
		} else if (pointIndex == static_cast<int>(pts.size()) - 1) {
			value.x = 1.f;
		}
		pts[static_cast<size_t>(pointIndex)] = value;
		std::sort(pts.begin(), pts.end(),
				  [](const ImVec2& a, const ImVec2& b) { return a.x < b.x; });
		pts.front().x = 0.f;
		pts.back().x = 1.f;
		syncToCurve();
		for (size_t i = 0; i < pts.size(); ++i) {
			if (std::abs(pts[i].x - value.x) < 1e-5f && std::abs(pts[i].y - value.y) < 1e-5f) {
				return static_cast<int>(i);
			}
		}
		return pointIndex;
	}

	void AddPoint(size_t, ImVec2 value) override {
		value.x = std::clamp(value.x, 0.f, 1.f);
		value.y = std::clamp(value.y, 0.f, 1.f);
		if (value.x <= 0.f || value.x >= 1.f) {
			return;
		}
		pts.push_back(value);
		std::sort(pts.begin(), pts.end(),
				  [](const ImVec2& a, const ImVec2& b) { return a.x < b.x; });
		syncToCurve();
	}

	unsigned int GetBackgroundColor() override { return 0xFF202020; }
};

} // namespace

bool CurveEditor(const char* id, ecs::CCurve& curve, const ImVec2& size, bool showPresetCombo) {
	ImGui::PushID(id);
	bool changed = false;

	if (showPresetCombo) {
		int preset = static_cast<int>(curve.preset);
		if (ImGui::Combo("Preset", &preset, ecs::CCurve::kPresetNames, ecs::CCurve::kPresetCount)) {
			curve::applyPreset(curve, static_cast<ecs::CCurve::Preset>(preset));
			changed = true;
		}
		int interp = static_cast<int>(curve.interp);
		if (ImGui::Combo("Interp", &interp, ecs::CCurve::kInterpNames, ecs::CCurve::kInterpCount)) {
			curve.interp = static_cast<ecs::CCurve::Interp>(interp);
			changed = true;
		}
	}

	CurveDelegate del(curve);
	ImVec2 editSize = size;
	if (editSize.x <= 0.f) {
		editSize.x = ImGui::GetContentRegionAvail().x;
	}
	if (editSize.y <= 0.f) {
		editSize.y = 140.f;
	}
	ImCurveEdit::Edit(del, editSize, static_cast<unsigned>(ImGui::GetID("##curve")));
	if (del.dirty) {
		changed = true;
	}

	ImGui::PopID();
	return changed;
}

} // namespace vector_edit
} // namespace rigkit
