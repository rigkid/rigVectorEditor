#include "app.h"

#include <spdlog/spdlog.h>

#include "core/RigKitEngine.h"
#include "core/pack/MPack.h"
#include "packs/rigComponent/src/PathFlatten.h"
#include "packs/rigComponent/src/rig.h"
#include "packs/rigComponent/src/rigComponent.h"
#include "packs/rigImGui/src/ImGuiPanel.h"
#include "packs/rigImGui/src/MWindow.h"
#include "packs/rigImGui/src/Mui.h"
#include "packs/rigImGui/src/rigImGui.h"
#include "packs/rigPlotComponent/src/CPaths.h"
#include "packs/rigPlotComponent/src/ParsedPathDoc.h"
#include "packs/rigPlotComponent/src/rigPlotComponent.h"
#include "packs/rigSystems/src/rigSystems.h"
#include "packs/rigVectorEditor/src/PathEditOps.h"
#include "packs/rigVectorEditor/src/rigVectorEditor.h"

namespace {
void presentBag(rigkit::MEcs& ecs, const rigkit::ecs::CPaths& bag, const char* name,
				float scale = 2.5f, float ox = 40.f, float oy = 40.f, float r = 0.25f,
				float g = 0.75f, float b = 0.95f) {
	std::vector<glm::vec3> positions;
	std::vector<uint32_t> indices;
	for (const auto& path : bag.paths) {
		const auto poly = rigkit::path::flattenPath(path, 0.5f);
		if (poly.size() < 2) {
			continue;
		}
		const uint32_t base = static_cast<uint32_t>(positions.size());
		for (size_t i = 0; i < poly.size(); ++i) {
			positions.emplace_back(poly[i].x * scale + ox, poly[i].y * scale + oy, 0.f);
			if (i + 1 < poly.size()) {
				indices.push_back(base + static_cast<uint32_t>(i));
				indices.push_back(base + static_cast<uint32_t>(i + 1));
			}
		}
	}
	if (positions.size() < 2) {
		return;
	}
	if (auto e = ecs.findEntity(name); e != entt::null) {
		ecs.destroyEntity(e);
	}
	rig::makeMesh(ecs, std::move(positions), std::move(indices), rigkit::ecs::CMesh::Mode::Lines,
				  rig::fill(r, g, b), name);
}
void bagFromParsed(const rigkit::plot::ParsedPathDoc& doc, rigkit::ecs::CPaths& bag) {
	for (const auto& layer : doc.layers) {
		for (const auto& p : layer.paths.paths) {
			bag.paths.push_back(p);
		}
	}
}
} // namespace

namespace {
class VectorPanel : public rigkit::ImGuiPanel {
  public:
	VectorPanel(rigkit::ecs::CPaths* bag, float* nudge)
		: ImGuiPanel("Vector Edit"), m_bag(bag), m_nudge(nudge) {}

  protected:
	void renderContents() override {
		ImGui::SliderFloat("Nudge X", m_nudge, -5.f, 5.f);
		if (ImGui::Button("Apply nudge") && m_bag && !m_bag->paths.empty()) {
			rigkit::pathEdit::translatePath(*m_bag, 0, {*m_nudge, 0.f});
		}
	}
	rigkit::ecs::CPaths* m_bag = nullptr;
	float* m_nudge = nullptr;
};
float g_nudge = 2.f;
} // namespace

void VectorHeroApp::setup() {
	spdlog::info("vector - PathEditOps translate");
	m_engine->setClearColor(0.10f, 0.11f, 0.14f, 1.f);
	auto* packs = m_engine->getPackManager();
	if (!packs) {
		return;
	}
	packs->registerPack(std::make_shared<rigkit::rigComponent>());
	packs->registerPack(std::make_shared<rigkit::rigSystems>());
	packs->registerPack(std::make_shared<rigkit::rigPlotComponent>());
	packs->registerPack(std::make_shared<rigkit::rigVectorEditor>());
	packs->registerPack(std::make_shared<rigkit::rigImGui>());
	packs->initAll();
	packs->setupAll();
	using Cmd = rigkit::ecs::CPath::Cmd;
	rigkit::ecs::CPath path;
	path.commands.push_back({Cmd::MoveTo, {40.f, 40.f}, {}, {}});
	path.commands.push_back({Cmd::CubicTo, {160.f, 40.f}, {70.f, 10.f}, {130.f, 70.f}});
	path.commands.push_back({Cmd::LineTo, {160.f, 100.f}, {}, {}});
	m_bag.paths.push_back(std::move(path));
	rigkit::pathEdit::translatePath(m_bag, 0, {10.f, 0.f});
	if (auto* ui = m_engine->getUiManager()) {
		auto* mui = dynamic_cast<rigkit::Mui*>(ui);
		if (auto* wm = mui ? mui->getWindowManager() : nullptr) {
			wm->createWindow<VectorPanel>(&m_bag, &g_nudge);
			wm->showWindow("Vector Edit");
		}
	}
}

void VectorHeroApp::update(float) {
	auto* ecs = m_engine->getECSManager();
	if (!ecs) {
		return;
	}
	presentBag(*ecs, m_bag, "vector-preview", 3.5f, 100.f, 120.f, 1.f, 0.55f, 0.35f);
}
