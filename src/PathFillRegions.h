#pragma once

#include <glm/glm.hpp>
#include <cstdint>
#include <vector>
#include "CPath.h"

namespace rigkit {
namespace pathEdit {

/** @brief Fill rule for compound path regions (matches SVG / TTF intent). */
enum class PathFillRule : uint8_t {
	NonZero = 0, ///< Winding - default for SVG and TrueType counters
	EvenOdd = 1
};

/**
 * @brief Resolve a (possibly compound) path to paint-ready outer polygons.
 * @details Clipper2 Union under @p rule, then keep only positive-area rings.
 * Hole rings (negative area) are omitted - counters stay empty, not
 * paper-punched. Prefer NonZero for text glyphs and SVG default fill-rule.
 * @warning Painting these outers directly covers counters - a hole ring is
 * *inside* its outer. Renderers must use fillMesh(), which triangulates
 * outer-with-holes so counters stay transparent.
 */
std::vector<std::vector<glm::vec2>> fillRegions(const ecs::CPath& path, float flattenTolMm = 0.5f,
												PathFillRule rule = PathFillRule::NonZero);

/**
 * @brief Paint-ready triangle mesh for a (possibly compound) path.
 * @details Clipper2 Union under @p rule into a PolyTree (outer rings own their
 * hole rings), then earcut per outer-with-holes. Counters (letter holes) stay
 * transparent. `rings` carries the solved boundary polylines (outers and
 * holes) so callers can stroke an anti-aliased edge over the raw triangles.
 */
struct FillMesh {
	std::vector<glm::vec2> vertices;
	std::vector<uint32_t> indices;			   ///< Triangle list (triples into vertices)
	std::vector<std::vector<glm::vec2>> rings; ///< Solved boundaries, closed implicitly
	bool empty() const { return indices.size() < 3; }
};

FillMesh fillMesh(const ecs::CPath& path, float flattenTolMm = 0.5f,
				  PathFillRule rule = PathFillRule::NonZero);

/**
 * @brief fillMesh of @p path intersected with the axis-aligned box (x,y,w,h).
 * @details Used to texture an image only inside both the frame contour and the
 * fitted content rectangle (letterbox stays empty; no UV clamp smear).
 */
FillMesh fillMeshClippedToRect(const ecs::CPath& path, float x, float y, float w, float h,
							   float flattenTolMm = 0.5f,
							   PathFillRule rule = PathFillRule::NonZero);

/**
 * @brief Paint-ready triangle mesh for the SVG stroke of a path.
 * @details Offsets every contour by half of @p widthMm with Clipper2 (SVG
 * defaults: miter joins, limit 4, butt caps; closed contours band both sides),
 * unions the bands and triangulates like fillMesh(). This is real stroke
 * geometry - self-crossings and joins render like an SVG viewer, not like a
 * chain of per-segment quads.
 */
FillMesh strokeMesh(const ecs::CPath& path, float widthMm, float flattenTolMm = 0.5f);

/** @brief EvenOdd fill regions (legacy name). Prefer fillRegions(..., EvenOdd). */
inline std::vector<std::vector<glm::vec2>> evenOddFillRegions(const ecs::CPath& path,
															  float flattenTolMm = 0.5f) {
	return fillRegions(path, flattenTolMm, PathFillRule::EvenOdd);
}

} // namespace pathEdit
} // namespace rigkit
