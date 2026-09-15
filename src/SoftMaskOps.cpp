#include "SoftMaskOps.h"

#include "PathEditOps.h"
#include "PathFlatten.h"

namespace rigkit {
namespace pathEdit {

bool pointInPolygon(const glm::vec2& p, const std::vector<glm::vec2>& poly) {
	if (poly.size() < 3) {
		return false;
	}
	bool inside = false;
	const size_t n = poly.size();
	for (size_t i = 0, j = n - 1; i < n; j = i++) {
		const glm::vec2& a = poly[i];
		const glm::vec2& b = poly[j];
		const bool intersect = ((a.y > p.y) != (b.y > p.y)) &&
							   (p.x < (b.x - a.x) * (p.y - a.y) / ((b.y - a.y) + 1e-12f) + a.x);
		if (intersect) {
			inside = !inside;
		}
	}
	return inside;
}

std::vector<glm::vec2> filterPolylineByMask(const std::vector<glm::vec2>& content,
										   const std::vector<glm::vec2>& maskPoly, bool invert) {
	std::vector<glm::vec2> out;
	if (content.size() < 2 || maskPoly.size() < 3) {
		return invert ? content : out;
	}
	out.reserve(content.size());
	bool haveRun = false;
	for (const auto& p : content) {
		const bool inside = pointInPolygon(p, maskPoly);
		const bool keep = invert ? !inside : inside;
		if (keep) {
			out.push_back(p);
			haveRun = true;
		} else if (haveRun) {
			// Break continuity: duplicate last kept as a gap marker by inserting NaN? Skip - drop
			// isolated segments by restarting when we next keep. Callers treat gaps as new runs if
			// we insert a sentinel; for line mesh we just skip outside points (soft fade).
			haveRun = false;
		}
	}
	return out;
}

float maskCoverageRatio(const std::vector<glm::vec2>& content,
						const std::vector<glm::vec2>& maskPoly, bool invert) {
	if (content.empty() || maskPoly.size() < 3) {
		return invert ? 1.f : 0.f;
	}
	int keep = 0;
	for (const auto& p : content) {
		const bool inside = pointInPolygon(p, maskPoly);
		if (invert ? !inside : inside) {
			++keep;
		}
	}
	return static_cast<float>(keep) / static_cast<float>(content.size());
}

bool resolveLayerMask(const ecs::CCompositePass& pass, const ecs::CPaths& bag,
					  std::vector<glm::vec2>& outMask, bool& outInvert, float flattenTolMm) {
	outMask.clear();
	outInvert = pass.invertMask;
	if (pass.maskSource != static_cast<int>(ecs::CompositeMaskSource::PathIndex)) {
		return false;
	}
	if (pass.maskPathIndex < 0 ||
		pass.maskPathIndex >= static_cast<int>(bag.paths.size())) {
		return false;
	}
	outMask = plot::flattenPath(bag.paths[static_cast<size_t>(pass.maskPathIndex)], flattenTolMm);
	return outMask.size() >= 3;
}

int appendFilledCircle(ecs::CPaths& bag, const glm::vec2& center, float radiusMm,
					   const glm::vec4& fill) {
	if (radiusMm <= 0.f) {
		return -1;
	}
	constexpr float k = 0.5522847498f;
	const float r = radiusMm;
	const float kx = r * k;
	const float ky = r * k;
	const float cx = center.x;
	const float cy = center.y;
	using Cmd = ecs::CPath::Cmd;
	ecs::CPath path;
	path.commands.push_back({Cmd::MoveTo, {cx + r, cy}, {}, {}});
	path.commands.push_back(
		{Cmd::CubicTo, {cx, cy + r}, {cx + r, cy + ky}, {cx + kx, cy + r}});
	path.commands.push_back(
		{Cmd::CubicTo, {cx - r, cy}, {cx - kx, cy + r}, {cx - r, cy + ky}});
	path.commands.push_back(
		{Cmd::CubicTo, {cx, cy - r}, {cx - r, cy - ky}, {cx - kx, cy - r}});
	path.commands.push_back(
		{Cmd::CubicTo, {cx + r, cy}, {cx + kx, cy - r}, {cx + r, cy - ky}});
	path.commands.push_back({Cmd::Close, {}, {}, {}});
	const int idx = static_cast<int>(bag.paths.size());
	bag.paths.push_back(std::move(path));
	setPathFillColor(bag, idx, fill);
	setPathStroked(bag, idx, false);
	return idx;
}

} // namespace pathEdit
} // namespace rigkit
