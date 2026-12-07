#include "PathOffsetOps.h"

#include "PathEditOps.h"
#include "PathFitOps.h"
#include "PathFlatten.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "clipper2/clipper.h"

namespace rigkit {
namespace pathEdit {
namespace {

using Clipper2Lib::FillRule;
using Clipper2Lib::JoinType;
using Clipper2Lib::PathD;
using Clipper2Lib::PathsD;

JoinType toClipperJoin(JoinStyle join) {
	switch (join) {
	case JoinStyle::Miter:
		return JoinType::Miter;
	case JoinStyle::Bevel:
		return JoinType::Bevel;
	case JoinStyle::Round:
	default:
		return JoinType::Round;
	}
}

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

ecs::CPath ringsToPolyline(const std::vector<std::vector<glm::vec2>>& rings) {
	ecs::CPath path;
	for (const auto& ring : rings) {
		if (ring.size() < 3) {
			continue;
		}
		path.commands.push_back({ecs::CPath::Cmd::MoveTo, ring[0], {}, {}});
		for (size_t i = 1; i < ring.size(); ++i) {
			path.commands.push_back({ecs::CPath::Cmd::LineTo, ring[i], {}, {}});
		}
		path.commands.push_back({ecs::CPath::Cmd::Close, {}, {}, {}});
	}
	return path;
}

ecs::CPath ringsToPath(const std::vector<std::vector<glm::vec2>>& rings, float tolMm) {
	ecs::CPath fitted = fitRingsToPath(rings, tolMm);
	if (!fitted.commands.empty()) {
		return fitted;
	}
	return ringsToPolyline(rings);
}

void copyPathStyle(ecs::CPaths& bag, int srcIndex, int dstIndex) {
	if (srcIndex < 0 || dstIndex < 0 || srcIndex >= static_cast<int>(bag.paths.size()) ||
		dstIndex >= static_cast<int>(bag.paths.size())) {
		return;
	}
	const size_t src = static_cast<size_t>(srcIndex);
	const size_t dst = static_cast<size_t>(dstIndex);
	const bool filled = bag.isFilled(src);
	const bool stroked = bag.isStroked(src);
	const glm::vec4 fillCol =
		src < bag.pathColors.size() ? bag.pathColors[src] : glm::vec4{0.f, 0.f, 0.f, 1.f};
	const glm::vec4 strokeCol = src < bag.pathStrokeColors.size() ? bag.pathStrokeColors[src]
																  : glm::vec4{0.f, 0.f, 0.f, 1.f};
	ensurePathPaintSlots(bag, dstIndex);
	bag.pathFilled[dst] = filled ? 1 : 0;
	bag.pathStroked[dst] = stroked ? 1 : 0;
	bag.pathColors[dst] = fillCol;
	bag.pathStrokeColors[dst] = strokeCol;
	bag.pathStrokeWidths[dst] = bag.strokeWidth(src, 1.f);
	bag.pathFillPaint[dst] = bag.fillPaint(src);
	bag.pathStrokePaint[dst] = bag.strokePaint(src);

	auto copySparse = [src, dst](auto& vec, const auto& missing) {
		if (src < vec.size()) {
			if (vec.size() <= dst) {
				vec.resize(dst + 1, missing);
			}
			vec[dst] = vec[src];
		}
	};
	copySparse(bag.pathFillStyle, ecs::kFillStyleNone);
	copySparse(bag.pathFillRule, static_cast<uint8_t>(0));
	copySparse(bag.pathDash, std::vector<float>{});
	copySparse(bag.pathDashOffset, 0.f);
	copySparse(bag.pathStrokeCap, static_cast<uint8_t>(0));
	copySparse(bag.pathStrokeJoin, static_cast<uint8_t>(0));
	copySparse(bag.pathMiterLimit, 4.f);
}

} // namespace

std::vector<std::vector<glm::vec2>> insetPolygons(const std::vector<std::vector<glm::vec2>>& rings,
												  float deltaMm, bool evenOdd, float arcTolMm,
												  JoinStyle join, float miterLimit) {
	std::vector<std::vector<glm::vec2>> result;
	const PathsD subject = toPathsD(rings);
	if (subject.empty()) {
		return result;
	}
	const PathsD normalized =
		Clipper2Lib::Union(subject, evenOdd ? FillRule::EvenOdd : FillRule::NonZero, 3);
	if (normalized.empty()) {
		return result;
	}
	const double absDelta = std::abs(static_cast<double>(deltaMm));
	// Clipper's default is |delta|/500 - fine for one offset, but concentric
	// inset repeats this and the vertex count explodes. With no caller
	// tolerance, 10% of the step (floor 0.05 mm) keeps round joins without
	// densifying every ring. A positive arcTolMm (document flatten) wins.
	const double arcTol = arcTolMm > 0.f ? std::max(0.01, static_cast<double>(arcTolMm))
										 : std::max(0.05, absDelta * 0.1);
	const double mitre = miterLimit > 0.f ? static_cast<double>(miterLimit) : 2.0;
	const PathsD offset =
		Clipper2Lib::InflatePaths(normalized, -static_cast<double>(deltaMm), toClipperJoin(join),
								  Clipper2Lib::EndType::Polygon, mitre, 3, arcTol);
	// Simplify runs on geometry the caller already flattened to arcTolMm; give
	// it only a slice of that budget so an offset ring cannot drift a full
	// flatten tol away from the true offset curve.
	const double simplifyEps =
		arcTolMm > 0.f ? std::max(0.0025, arcTol * 0.25) : std::min(arcTol, 0.15);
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

std::vector<std::vector<glm::vec2>> offsetPathRings(const ecs::CPath& path, bool evenOdd,
													float offsetMm, JoinStyle join,
													float miterLimit, float flattenTolMm) {
	const auto contours = plot::flattenPathContours(path, flattenTolMm);
	return insetPolygons(contours, -offsetMm, evenOdd, flattenTolMm, join, miterLimit);
}

std::vector<int> applyPathOffset(ecs::CPaths& bag, const std::vector<int>& indices, float offsetMm,
								 JoinStyle join, float miterLimit, float flattenTolMm,
								 bool keepOriginal) {
	std::vector<int> written;
	if (indices.empty()) {
		return written;
	}
	for (int i : indices) {
		if (i < 0 || i >= static_cast<int>(bag.paths.size())) {
			return written;
		}
	}

	struct Pending {
		int src = -1;
		ecs::CPath path;
	};
	std::vector<Pending> pending;
	pending.reserve(indices.size());
	for (int src : indices) {
		const bool evenOdd = bag.isEvenOdd(static_cast<size_t>(src));
		auto rings = offsetPathRings(bag.paths[static_cast<size_t>(src)], evenOdd, offsetMm, join,
									 miterLimit, flattenTolMm);
		ecs::CPath path = ringsToPath(rings, flattenTolMm);
		if (path.commands.empty()) {
			continue;
		}
		pending.push_back({src, std::move(path)});
	}
	if (pending.empty()) {
		return written;
	}

	written.reserve(pending.size());
	for (auto& item : pending) {
		const int idx = static_cast<int>(bag.paths.size());
		bag.paths.push_back(std::move(item.path));
		copyPathStyle(bag, item.src, idx);
		written.push_back(idx);
	}

	if (!keepOriginal) {
		std::vector<int> doomed = indices;
		std::sort(doomed.begin(), doomed.end(), std::greater<int>());
		doomed.erase(std::unique(doomed.begin(), doomed.end()), doomed.end());
		for (int i : doomed) {
			deletePath(bag, i);
			for (int& w : written) {
				if (w > i) {
					--w;
				}
			}
		}
	}
	return written;
}

} // namespace pathEdit
} // namespace rigkit
