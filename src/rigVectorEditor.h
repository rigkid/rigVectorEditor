#pragma once

#include "core/pack/IPack.h"

namespace rigkit {

/** @brief CPaths edit ops (anchors / strokes). UI stays in rigPlotterUi. */
class rigVectorEditor : public IPack {
  public:
	rigVectorEditor();
	bool init() override;
	void setup() override;
};

} // namespace rigkit
