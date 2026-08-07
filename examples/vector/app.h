#pragma once
#include "core/U_core.h"
#include "packs/rigPlotComponent/src/CPaths.h"

class VectorHeroApp : public rigkit::IApp {
  public:
	VectorHeroApp() {
		window().width = 800;
		window().height = 600;
		window().title = "rigVectorEditor - vector";
	}
	void setup() override;
	void update(float dt) override;
	void draw() override {}

  private:
	rigkit::ecs::CPaths m_bag;
};
