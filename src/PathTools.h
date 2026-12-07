#pragma once

/**
 * @brief Shared path pick / marquee / pen helpers for the editing surface.
 * @details Geometry and hit logic live here; shells wrap undo and paint.
 * Prefer svgEditor's visibility-aware cross-layer pick, and PaintPlotter's
 * curve-aware `segmentHitT`.
 */

#include <glm/glm.hpp>
#include <cstdint>
#include <vector>

#include "ecs/MEcs.h"
#include "CPath.h"
#include "CPathEditSelection.h"
#include "CPaths.h"
#include "CPlotLayer.h"
#include "CToolPaint.h"
#include "PathBounds.h"
#include "PathEditOps.h"

namespace rigkit {
namespace artboards {

/** @brief Parameter t along a segment for Pen-Add insert (0.05-0.95). */
float segmentHitT(const ecs::CPath& path, int commandIndex, const glm::vec2& mm);

/**
 * @brief Top-most path hit across layers (high index first).
 * @details Skips invisible / locked layers when `CPlotLayer` is present.
 * @param includeTravels when false, travel paths are skipped.
 * @param includeStamps when false, non-travel stamp paths (`stampStep >= 0`) are skipped.
 */
bool pickHitAcrossLayers(MEcs& ecs, const std::vector<entt::entity>& layers, const glm::vec2& mm,
						 float tolMm, int& outLayer, int& outPath, int& outCmd,
						 ecs::PathEditPart& outPart, bool includeTravels = false,
						 bool includeStamps = true);

/** @brief Axis-aligned rect vs path bounds. */
bool boundsIntersectRect(const path::PathBounds& b, float x0, float y0, float x1, float y1);

/**
 * @brief Paths on one bag whose bounds intersect the marquee.
 * @param layerIndex written into each hit.
 */
std::vector<ecs::PathSelRef> marqueeHitsBag(const ecs::CPaths& bag, int layerIndex,
											const glm::vec2& a, const glm::vec2& b,
											float flattenTolMm = 0.5f, bool includeTravels = false,
											bool includeStamps = true);

/**
 * @brief Paths whose bounds intersect the marquee (visible unlocked layers).
 * @param includeTravels when false, travel paths are skipped.
 * @param includeStamps when false, non-travel stamp paths (`stampStep >= 0`) are skipped.
 */
std::vector<ecs::PathSelRef> marqueeHits(MEcs& ecs, const std::vector<entt::entity>& layers,
										 const glm::vec2& a, const glm::vec2& b,
										 float flattenTolMm = 0.5f, bool includeTravels = false,
										 bool includeStamps = true);

/** @brief Apply marquee hits to selection (Shift = add). */
void applyMarqueeHits(ecs::CPathEditSelection& sel, const std::vector<ecs::PathSelRef>& hits,
					  bool shiftAdd);

enum class PenClickAction : uint8_t { None = 0, Close, BeginNew, StartPreview };

/**
 * @brief Decide pen-tool click action from bag + selection + mouse.
 * @param closeTolMm distance to path start that closes the path.
 */
PenClickAction penClickAction(const ecs::CPaths& bag, int pathIndex, const glm::vec2& mouseMm,
							  float closeTolMm);

enum class PenCommitKind : uint8_t { Line = 0, Cubic, FirstHandle };

/**
 * @brief Commit pen rubber-band: click = line, drag = cubic (SVG c1/c2 order).
 * @details `c1` is the outgoing handle of the previous point (@p ioOutgoing when set);
 * `c2` is the incoming handle at @p down (mirror of the drag). Drag also writes the
 * next outgoing into @p ioOutgoing. When the path is only a MoveTo, drag sets the
 * first outgoing handle and appends nothing (`FirstHandle`).
 * @return false if append failed; @p outKind set on success.
 */
bool penCommitPreview(ecs::CPaths& bag, int pathIndex, const glm::vec2& down,
					  const glm::vec2& mouseMm, float clickTolMm, bool& ioHasOutgoing,
					  glm::vec2& ioOutgoing, PenCommitKind& outKind);

/** @brief Last non-Close endpoint of an open path. */
bool pathEndPoint(const ecs::CPaths& bag, int pathIndex, glm::vec2& out);

/**
 * @brief Stamp the working Fill / Stroke onto a freshly created path.
 * @details Mirrors `CToolPaint` into the per-path paint slots (colors are
 * written even when a slot is off, so toggling Fill later keeps the hue).
 */
void applyToolPaint(ecs::CPaths& bag, int pathIndex, const ecs::CToolPaint& paint);

/** @brief Closed rectangle path inscribed in the @p mn to @p mx drag box. */
ecs::CPath makeRectPath(const glm::vec2& mn, const glm::vec2& mx);

/** @brief Closed ellipse path inscribed in the @p mn to @p mx drag box (cubic kappa). */
ecs::CPath makeEllipsePath(const glm::vec2& mn, const glm::vec2& mx);

/**
 * @brief Open spiral inscribed in the @p mn to @p mx drag box, as cubic curves.
 * @details Archimedean: radius grows linearly, so the gaps stay even.
 * Logarithmic: each turn multiplies the radius by @p growth. Handles match
 * the spiral tangent, so the path stays a curve rather than a polyline.
 */
ecs::CPath makeSpiralPath(const glm::vec2& mn, const glm::vec2& mx, float turns, float inner,
						  float growth, bool logarithmic);

} // namespace artboards
} // namespace rigkit
