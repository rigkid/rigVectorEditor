#pragma once

#include <glm/glm.hpp>
#include <cstdint>
#include <string>
#include <vector>

#include "CPaintLibrary.h"
#include "CPathEditSelection.h"
#include "CPaths.h"

namespace rigkit {
namespace pathEdit {

/** @brief Translate every command point (and bezier controls) of one path. */
bool translatePath(ecs::CPath& path, const glm::vec2& delta);
bool translatePath(ecs::CPaths& bag, int pathIndex, const glm::vec2& delta);

/**
 * @brief Scale every command point (and bezier controls) about @p originMm.
 * @param sx Scale on X (negative reflects).
 * @param sy Scale on Y (negative reflects).
 */
bool scalePath(ecs::CPath& path, const glm::vec2& originMm, float sx, float sy);
bool scalePath(ecs::CPaths& bag, int pathIndex, const glm::vec2& originMm, float sx, float sy);

/**
 * @brief Rotate every command point (and bezier controls) about @p originMm.
 * @param radians Counter-clockwise angle in radians.
 */
bool rotatePath(ecs::CPath& path, const glm::vec2& originMm, float radians);
bool rotatePath(ecs::CPaths& bag, int pathIndex, const glm::vec2& originMm, float radians);

/** @brief Erase one path and keep parallel arrays aligned. */
bool deletePath(ecs::CPaths& bag, int pathIndex);

/** @brief Nudge MoveTo/LineTo/curve endpoint (+ controls for that command). */
bool nudgeCommand(ecs::CPath& path, int commandIndex, const glm::vec2& delta);
bool nudgeCommand(ecs::CPaths& bag, int pathIndex, int commandIndex, const glm::vec2& delta);

/** @brief Clear all paths on a bag. */
void clearPaths(ecs::CPaths& bag);

/**
 * @brief Nearest path/command to a paper-space point (mm).
 * @param outCommandIndex Optional; set to nearest MoveTo/LineTo/curve endpoint.
 * @return Path index, or -1 if none within @p maxDistMm.
 */
int pickNearest(const ecs::CPaths& bag, const glm::vec2& mm, float maxDistMm,
				int* outCommandIndex = nullptr);

/**
 * @brief Prefer endpoint / cubic controls, then segment, within @p maxDistMm.
 * @details When nothing is within tolerance, the bag overload also tests the
 * interior of filled paths (topmost first, honoring the fill rule) and
 * reports `PathEditPart::Fill` with `outCommand` = -1.
 * @param includeTravels When false, skip paths marked travel (pen-up).
 * @param includeStamps When false, skip non-travel stamp paths (`stampStep >= 0`).
 * @return true when a hit was found; fills out indices and part.
 */
bool pickHit(const ecs::CPath& path, const glm::vec2& mm, float maxDistMm, int& outCommand,
			 ecs::PathEditPart& outPart);
bool pickHit(const ecs::CPaths& bag, const glm::vec2& mm, float maxDistMm, int& outPath,
			 int& outCommand, ecs::PathEditPart& outPart, bool includeTravels = true,
			 bool includeStamps = true);

/**
 * @brief Drag the current hit: endpoint carries its own handles; C1/C2 move alone.
 * @details Endpoint drags move the anchor plus the handles attached to it -
 * this segment's c2 and the next segment's c1 (never c.c1, which hangs off the
 * previous anchor). On closed contours the coincident MoveTo / last-endpoint
 * twin moves too.
 * @param mirrorHandles Keep the shared anchor smooth: rotate the neighboring
 * segment's paired handle collinear across that anchor, preserving its length
 * (c1 pairs with the previous segment's c2; c2 with the next segment's c1;
 * wraps on closed contours).
 * @param snapAngle45 Constrain a dragged C1/C2 handle to the nearest
 * 45-degree ray from its anchor, keeping length (Shift in the editor).
 * Mirroring follows the snapped direction.
 */
bool moveHit(ecs::CPath& path, int commandIndex, ecs::PathEditPart part, const glm::vec2& delta,
			 bool mirrorHandles = false, bool snapAngle45 = false);
bool moveHit(ecs::CPaths& bag, int pathIndex, int commandIndex, ecs::PathEditPart part,
			 const glm::vec2& delta, bool mirrorHandles = false, bool snapAngle45 = false);

/**
 * @brief Smooth the anchor at @p commandIndex: collinear handles through it.
 * @details Touches only the anchor's own handles - this segment's c2 and the
 * next segment's c1 (same topology as moveHit). Neighbor segments convert to
 * cubics shape-preserving when needed; wraps on closed contours.
 */
bool setEndpointSmooth(ecs::CPath& path, int commandIndex);
bool setEndpointSmooth(ecs::CPaths& bag, int pathIndex, int commandIndex);

/**
 * @brief Corner the anchor at @p commandIndex: retract its two handles onto it.
 * @details Only the anchor's own handles (this segment's c2, next segment's
 * c1); the neighbor anchors keep theirs.
 */
bool setEndpointCorner(ecs::CPath& path, int commandIndex);
bool setEndpointCorner(ecs::CPaths& bag, int pathIndex, int commandIndex);

/** @brief Toggle Corner <-> Smooth at the anchor (double-click in the editor). */
bool toggleEndpointSmooth(ecs::CPath& path, int commandIndex);
bool toggleEndpointSmooth(ecs::CPaths& bag, int pathIndex, int commandIndex);

/**
 * @brief True when the anchor has unretracted handles (smooth, not corner).
 * @details Same test `toggleEndpointSmooth` uses. Does not write the path.
 */
bool endpointIsSmooth(const ecs::CPath& path, int commandIndex);

/**
 * @brief Insert an anchor on the segment ending at @p commandIndex (t in 0..1).
 * @return New command index, or -1 on failure.
 */
int insertOnSegment(ecs::CPath& path, int commandIndex, float t);
int insertOnSegment(ecs::CPaths& bag, int pathIndex, int commandIndex, float t);

/** @brief Delete one command (not the sole MoveTo); keep parallel path arrays. */
bool deleteCommand(ecs::CPath& path, int commandIndex);
bool deleteCommand(ecs::CPaths& bag, int pathIndex, int commandIndex);

/**
 * @brief Append a copy of a path with its per-path style (Ctrl-drag duplicate).
 * @return New path index, or -1 on failure.
 */
int duplicatePath(ecs::CPaths& bag, int pathIndex);

/**
 * @brief Swap two paths in draw order, carrying every per-path style slot.
 * @details Later index paints on top; adjacent swaps move a path up/down the stack.
 */
bool swapPaths(ecs::CPaths& bag, int a, int b);

/**
 * @brief Start a new stroked path with MoveTo at @p mm.
 * @return New path index, or -1 on failure.
 */
int beginPath(ecs::CPaths& bag, const glm::vec2& mm);

/** @brief Append LineTo on an open path. */
bool appendLineTo(ecs::CPaths& bag, int pathIndex, const glm::vec2& mm);

/**
 * @brief Append CubicTo: SVG controls @p c1/@p c2, end at @p end.
 * @details `c1` is outgoing from the previous point; `c2` is incoming at @p end.
 */
bool appendCubicTo(ecs::CPaths& bag, int pathIndex, const glm::vec2& c1, const glm::vec2& c2,
				   const glm::vec2& end);

/** @brief Append Close and snap current point to the path's MoveTo. */
bool closePath(ecs::CPaths& bag, int pathIndex);

/** @brief First MoveTo of the path, or false if none. */
bool pathStartPoint(const ecs::CPaths& bag, int pathIndex, glm::vec2& out);

/** @brief Ensure parallel paint arrays cover @p pathIndex. */
bool ensurePathPaintSlots(ecs::CPaths& bag, int pathIndex);

bool setPathFilled(ecs::CPaths& bag, int pathIndex, bool filled);
bool setPathStroked(ecs::CPaths& bag, int pathIndex, bool stroked);
bool setPathFillColor(ecs::CPaths& bag, int pathIndex, const glm::vec4& rgba);
bool setPathStrokeColor(ecs::CPaths& bag, int pathIndex, const glm::vec4& rgba);
bool setPathStrokeWidth(ecs::CPaths& bag, int pathIndex, float widthMm);
bool setPathStrokeCap(ecs::CPaths& bag, int pathIndex, uint8_t cap);
bool setPathStrokeJoin(ecs::CPaths& bag, int pathIndex, uint8_t join);
bool setPathMiterLimit(ecs::CPaths& bag, int pathIndex, float miterLimit);
bool setPathDash(ecs::CPaths& bag, int pathIndex, const std::vector<float>& dash,
				 float dashOffsetMm = 0.f);

/**
 * @brief Set a uniform depth offset (mm) on every anchor of a path.
 * @details Positive lifts toward tool-up. Clears to empty when all zeros.
 */
bool setPathDepth(ecs::CPaths& bag, int pathIndex, float depthMm);

/**
 * @brief Set depth offset at one command anchor (skips Close).
 * @param commandIndex Index into path.commands (Close commands are ignored).
 */
bool setAnchorDepth(ecs::CPaths& bag, int pathIndex, int commandIndex, float depthMm);

/** @brief Depth at a command anchor, or 0 if unset / Close. */
float anchorDepth(const ecs::CPaths& bag, int pathIndex, int commandIndex);

/** @brief Assign library gradient (−1 = solid from pathColors). */
bool setPathFillPaint(ecs::CPaths& bag, int pathIndex, int32_t paintIndex);
bool setPathStrokePaint(ecs::CPaths& bag, int pathIndex, int32_t paintIndex);

/** @brief Append a 2-stop linear gradient; returns index. */
int addLinearGradient(ecs::CPaintLibrary& lib, const std::string& name, const glm::vec4& a,
					  const glm::vec4& b, float angleDeg = 0.f);

/** @brief Append a 2-stop radial gradient; returns index. */
int addRadialGradient(ecs::CPaintLibrary& lib, const std::string& name, const glm::vec4& a,
					  const glm::vec4& b);

/** @brief Summary of a connected-path stitch pass. */
struct JoinPathsResult {
	int joinedCount = 0;			   ///< Open paths absorbed into chains.
	int closedCount = 0;			   ///< Chains closed into loops (start met end).
	std::vector<int> survivingIndices; ///< Post-join indices of touched paths.
};

/**
 * @brief Stitch open single-contour paths whose endpoints meet within @p tolMm.
 * @details Preserves LineTo / CubicTo / QuadTo / ArcTo (reversing curves when
 * joining end-to-end or start-to-start). Closes chains whose start and end meet
 * within @p tolMm. Empty @p pathIndices considers every non-travel path in @p bag.
 */
JoinPathsResult joinConnectedPaths(ecs::CPaths& bag, const std::vector<int>& pathIndices,
								   float tolMm = 0.02f);

} // namespace pathEdit
} // namespace rigkit
