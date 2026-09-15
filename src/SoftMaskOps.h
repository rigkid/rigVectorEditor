#pragma once

#include <cstdint>
#include <glm/glm.hpp>
#include <vector>

#include "CCompositePass.h"
#include "CPath.h"
#include "CPaths.h"

namespace rigkit {
namespace pathEdit {

/** @brief Even-odd point-in-polygon for a closed polyline. */
bool pointInPolygon(const glm::vec2& p, const std::vector<glm::vec2>& poly);

/**
 * @brief Soft-mask a polyline: keep midpoints inside (or outside if invert).
 * @return Filtered polyline (may be empty); consecutive kept samples.
 */
std::vector<glm::vec2> filterPolylineByMask(const std::vector<glm::vec2>& content,
										   const std::vector<glm::vec2>& maskPoly, bool invert);

/**
 * @brief Fraction of content samples inside the mask (0..1) after invert.
 * @details Used by smokes / dirty preview; not a per-frame GLES compositor.
 */
float maskCoverageRatio(const std::vector<glm::vec2>& content,
						const std::vector<glm::vec2>& maskPoly, bool invert);

/**
 * @brief Flatten layer mask path when CCompositePass has PathIndex mask.
 * @return true and filled @p outMask when a usable mask polyline exists.
 */
bool resolveLayerMask(const ecs::CCompositePass& pass, const ecs::CPaths& bag,
					  std::vector<glm::vec2>& outMask, bool& outInvert, float flattenTolMm = 0.5f);

/** @brief Append a filled circle path; returns new index or -1. */
int appendFilledCircle(ecs::CPaths& bag, const glm::vec2& center, float radiusMm,
					   const glm::vec4& fill = {0.2f, 0.6f, 1.f, 0.35f});

} // namespace pathEdit
} // namespace rigkit
