#pragma once

#include <glm/glm.hpp>
#include <vector>

#include "CPathEditSelection.h"
#include "CPaths.h"
#include "ecs/MEcs.h"

namespace rigkit {
namespace pathEdit {

/** @brief Align / distribute target frame (mm). */
struct AlignFrame {
	float minX = 0.f;
	float minY = 0.f;
	float maxX = 210.f;
	float maxY = 297.f;
};

enum class PathAlignOp : int {
	Left = 0,
	Right = 1,
	Top = 2,
	Bottom = 3,
	HCenter = 4,
	VCenter = 5,
	DistributeH = 6,
	DistributeV = 7
};

/**
 * @brief Align or distribute selected paths inside @p frame (single bag).
 * @details Translates only (no scale). Distribute needs 3+ paths; align needs 1+.
 */
bool applyPathAlign(ecs::CPaths& bag, const std::vector<int>& indices, PathAlignOp op,
					const AlignFrame& frame, float flattenTolMm = 0.5f);

/**
 * @brief Align / distribute across layers (selection refs).
 * @param layers Entities in `VectorDoc::layerEntities()` order.
 */
bool applyPathAlignRefs(MEcs& ecs, const std::vector<entt::entity>& layers,
						const std::vector<ecs::PathSelRef>& refs, PathAlignOp op,
						const AlignFrame& frame, float flattenTolMm = 0.5f);

} // namespace pathEdit
} // namespace rigkit
