#include "rigVectorEditor.h"

#include <spdlog/spdlog.h>
#include "core/pack/PackRegistry.h"

namespace rigkit {

rigVectorEditor::rigVectorEditor() : IPack("rigVectorEditor") {
	

}

bool rigVectorEditor::init() {
	spdlog::info("[rigVectorEditor] init");
	return true;
}

void rigVectorEditor::setup() {
	spdlog::info("[rigVectorEditor] setup (PathEditOps ready)");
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
