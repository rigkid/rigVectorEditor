#include "PathOffsetOps.h"

#include <algorithm>
#include <cmath>

#include "clipper2/clipper.h"

namespace rigkit {
namespace pathEdit {
namespace {

using Clipper2Lib::FillRule;
using Clipper2Lib::PathD;
using Clipper2Lib::PathsD;

PathsD toPathsD(const std::vector<std::vector<glm::vec2>>& rings) {
	PathsD out;
	out.reserve(rings.size());
	for (const auto& ring : rings) {
		PathD pd;
		pd.reserve(ring.size());
		for (const auto& p : ring) {
			pd.emplace_back(static_cast<double>(p.x), static_cast<double>(p.y));
		}
		if (pd.size() >= 2) {
			const auto& a = pd.front();
			const auto& b = pd.back();
			if (std::abs(a.x - b.x) < 1e-9 && std::abs(a.y - b.y) < 1e-9) {
				pd.pop_back();
			}
		}
		if (pd.size() >= 3) {
			out.push_back(std::move(pd));
		}
	}
	return out;
}

} // namespace

std::vector<std::vector<glm::vec2>> insetPolygons(const std::vector<std::vector<glm::vec2>>& rings,
												  float deltaMm, bool evenOdd) {
	std::vector<std::vector<glm::vec2>> result;
	const PathsD subject = toPathsD(rings);
	if (subject.empty()) {
		return result;
	}
	const PathsD normalized = Clipper2Lib::Union(
		subject, evenOdd ? FillRule::EvenOdd : FillRule::NonZero, 3);
	if (normalized.empty()) {
		return result;
	}
	const double absDelta = std::abs(static_cast<double>(deltaMm));
	// Default Clipper arc tolerance is |delta|/500 - fine for one offset, but
	// concentric inset repeats this and the vertex count explodes. 10% of the
	// step (floor 0.05mm) keeps round joins without densifying every ring.
	const double arcTol = std::max(0.05, absDelta * 0.1);
	const PathsD offset =
		Clipper2Lib::InflatePaths(normalized, -static_cast<double>(deltaMm),
								  Clipper2Lib::JoinType::Round, Clipper2Lib::EndType::Polygon,
								  2.0, 3, arcTol);
	const double simplifyEps = std::min(arcTol, 0.15);
	const PathsD simple = Clipper2Lib::SimplifyPaths(offset, simplifyEps, true);
	result.reserve(simple.size());
	for (const auto& ring : simple) {
		if (ring.size() < 3) {
			continue;
		}
		std::vector<glm::vec2> out;
		out.reserve(ring.size());
		for (const auto& p : ring) {
			out.push_back({static_cast<float>(p.x), static_cast<float>(p.y)});
		}
		result.push_back(std::move(out));
	}
	return result;
}

} // namespace pathEdit
} // namespace rigkit
