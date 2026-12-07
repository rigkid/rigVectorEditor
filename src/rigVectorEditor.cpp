#include "rigVectorEditor.h"

#include <spdlog/spdlog.h>
#include "CPathEditSelection.h"
#include "core/RigKitEngine.h"
#include "core/pack/PackRegistry.h"
#include "ecs/MEcs.h"

namespace rigkit {

rigVectorEditor::rigVectorEditor() : IPack("rigVectorEditor") {}

bool rigVectorEditor::init() {
	spdlog::info("[rigVectorEditor] init");
	return true;
}

void rigVectorEditor::setup() {
	if (auto* engine = getEngine()) {
		if (auto* ecs = engine->getECSManager()) {
			ecs->registerComponent<ecs::CPathEditSelection>("PathEditSelection", true);
		}
	}
	spdlog::info("[rigVectorEditor] setup (PathEditOps + PathTools + PathFitOps ready)");
}

} // namespace rigkit

namespace {
struct rigVectorEditorRegistrar {
	rigVectorEditorRegistrar() {
		rigkit::PackRegistry::instance().addFactory("rigVectorEditor", []() {
			return std::shared_ptr<rigkit::IPack>(std::make_shared<rigkit::rigVectorEditor>());
		});
	}
};
static rigVectorEditorRegistrar rigVectorEditor_auto_reg;
} // namespace
