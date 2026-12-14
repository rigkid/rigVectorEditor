#pragma once

#include <glm/glm.hpp>
#include <vector>

#include "CPath.h"

namespace rigkit {
namespace pathEdit {

/**
 * @brief Controls polyline-to-curve fitting and path simplification.
 * @details Pure value parameters - no UI or ECS state.
 */
struct CurveFitOptions {
	/// Allowed curve deviation (mm). Same meaning as flatten tolerance.
	float tolMm = 0.1f;
	/// Turns sharper than this angle (degrees) stay crisp corners.
	float cornerAngleDeg = 35.f;
	/// Emit SVG ArcTo where a smooth span matches a circular arc within tolerance.
	bool preferArcs = false;
	/// Flatten and re-fit existing CubicTo / QuadTo / ArcTo segments too.
	bool refitExistingCurves = false;
};

/**
 * @brief Fit closed Clipper rings back to LineTo / CubicTo (Schneider-style).
 * @details Sharp corners stay corners (miter/bevel). Round joins become cubics.
 * @p tolMm is the allowed chord error - same meaning as flatten tolerance.
 * Falls back to a polyline ring if a span cannot be fitted.
 */
ecs::CPath fitRingsToPath(const std::vector<std::vector<glm::vec2>>& rings, float tolMm);

/**
 * @brief Fit an open or closed polyline to LineTo / CubicTo (or ArcTo when preferArcs).
 * @details Preserves sharp corners and straight runs, collapses collinear vertices,
 * and replaces smooth multi-segment runs with minimal curves within opts.tolMm.
 */
ecs::CPath fitPolylineToPath(const std::vector<glm::vec2>& points, bool closed,
							 const CurveFitOptions& opts = {});

/**
 * @brief Simplify and fit dense LineTo runs in an existing CPath to smooth curves.
 * @details Multi-contour safe. Keeps existing CubicTo / QuadTo / ArcTo commands
 * intact unless opts.refitExistingCurves is true.
 */
ecs::CPath fitPathToCurves(const ecs::CPath& src, const CurveFitOptions& opts = {});

} // namespace pathEdit
} // namespace rigkit
