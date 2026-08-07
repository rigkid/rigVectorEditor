#include "PathBooleanOps.h"
#include "PathEditOps.h"
#include "PathFlatten.h"

#include <algorithm>
#include <cmath>

#include "clipper2/clipper.h"

namespace rigkit {
namespace pathEdit {
namespace {

using Clipper2Lib::ClipType;
using Clipper2Lib::FillRule;
using Clipper2Lib::PathD;
using Clipper2Lib::PathsD;

struct PaintSnap {
	glm::vec4 fill{0.f, 0.f, 0.f, 1.f};
	glm::vec4 stroke{0.f, 0.f, 0.f, 1.f};
	uint8_t filled = 1;
	uint8_t stroked = 0;
	float strokeWidth = 1.f;
	int32_t fillPaint = ecs::kPaintSolid;
	int32_t strokePaint = ecs::kPaintSolid;
};

PaintSnap snapPaint(const ecs::CPaths& bag, int pathIndex) {
	PaintSnap s;
	const size_t i = static_cast<size_t>(pathIndex);
	if (i < bag.pathColors.size()) {
		s.fill = bag.pathColors[i];
	}
	if (i < bag.pathStrokeColors.size()) {
		s.stroke = bag.pathStrokeColors[i];
	}
	if (i < bag.pathFilled.size()) {
		s.filled = bag.pathFilled[i];
	}
	if (i < bag.pathStroked.size()) {
		s.stroked = bag.pathStroked[i];
	}
	if (i < bag.pathStrokeWidths.size()) {
		s.strokeWidth = bag.pathStrokeWidths[i];
	}
	if (i < bag.pathFillPaint.size()) {
		s.fillPaint = bag.pathFillPaint[i];
	}
	if (i < bag.pathStrokePaint.size()) {
		s.strokePaint = bag.pathStrokePaint[i];
	}
	return s;
}

void applyPaint(ecs::CPaths& bag, int pathIndex, const PaintSnap& s) {
	ensurePathPaintSlots(bag, pathIndex);
	const size_t i = static_cast<size_t>(pathIndex);
	bag.pathColors[i] = s.fill;
	bag.pathStrokeColors[i] = s.stroke;
	bag.pathFilled[i] = s.filled ? 1 : 0;
	bag.pathStroked[i] = s.stroked ? 1 : 0;
	bag.pathStrokeWidths[i] = s.strokeWidth;
	bag.pathFillPaint[i] = s.fillPaint;
	bag.pathStrokePaint[i] = s.strokePaint;
}

PathD polyToPathD(const std::vector<glm::vec2>& poly) {
	PathD out;
	out.reserve(poly.size());
	for (const auto& p : poly) {
		out.emplace_back(static_cast<double>(p.x), static_cast<double>(p.y));
	}
	if (out.size() >= 2) {
		const auto& a = out.front();
		const auto& b = out.back();
		if (std::abs(a.x - b.x) < 1e-9 && std::abs(a.y - b.y) < 1e-9) {
			out.pop_back();
		}
	}
	return out;
}

ClipType toClipType(PathBooleanOp op) {
	switch (op) {
	case PathBooleanOp::Unite:
		return ClipType::Union;
	case PathBooleanOp::MinusFront:
		return ClipType::Difference;
	case PathBooleanOp::Intersect:
		return ClipType::Intersection;
	case PathBooleanOp::Exclude:
		return ClipType::Xor;
	}
	return ClipType::Union;
}

/** All closed contours of a (possibly compound) path as Clipper rings. */
PathsD pathContoursD(const ecs::CPath& path, float flattenTolMm) {
	PathsD out;
	for (const auto& contour : plot::flattenPathContours(path, flattenTolMm)) {
		auto pd = polyToPathD(contour);
		if (pd.size() >= 3) {
			out.push_back(std::move(pd));
		}
	}
	return out;
}

/**
 * Contours normalized to NonZero semantics. EvenOdd paths get a self-union
 * under EvenOdd first, so their same-winding counters survive the boolean
 * (which always clips NonZero).
 */
PathsD normalizedContoursD(const ecs::CPaths& bag, int index, float flattenTolMm) {
	PathsD rings = pathContoursD(bag.paths[static_cast<size_t>(index)], flattenTolMm);
	if (!bag.isEvenOdd(static_cast<size_t>(index)) || rings.size() < 2) {
		return rings;
	}
	Clipper2Lib::ClipperD normalizer(3);
	normalizer.AddSubject(rings);
	PathsD solved;
	if (!normalizer.Execute(ClipType::Union, FillRule::EvenOdd, solved) || solved.empty()) {
		return rings;
	}
	return solved;
}

/** One compound CPath from an outer ring plus its hole rings (counters survive). */
int appendCompoundPath(ecs::CPaths& bag, const std::vector<const PathD*>& rings,
					   const PaintSnap& paint) {
	ecs::CPath path;
	for (const PathD* ring : rings) {
		if (!ring || ring->size() < 3) {
			continue;
		}
		path.commands.push_back({ecs::CPath::Cmd::MoveTo,
								 {static_cast<float>((*ring)[0].x), static_cast<float>((*ring)[0].y)},
								 {},
								 {}});
		for (size_t i = 1; i < ring->size(); ++i) {
			path.commands.push_back(
				{ecs::CPath::Cmd::LineTo,
				 {static_cast<float>((*ring)[i].x), static_cast<float>((*ring)[i].y)},
				 {},
				 {}});
		}
		path.commands.push_back({ecs::CPath::Cmd::Close, {}, {}, {}});
	}
	if (path.commands.empty()) {
		return -1;
	}
	const int idx = static_cast<int>(bag.paths.size());
	bag.paths.push_back(std::move(path));
	applyPaint(bag, idx, paint);
	if (!paint.filled && !paint.stroked) {
		setPathFilled(bag, idx, true);
	}
	return idx;
}

/** Walk a PolyTree: each outer + its holes become one compound path; recurse islands. */
void emitTreePolys(const Clipper2Lib::PolyPathD& outer, ecs::CPaths& bag, const PaintSnap& paint,
				   int& written) {
	std::vector<const PathD*> rings;
	rings.push_back(&outer.Polygon());
	for (const auto& hole : outer) {
		rings.push_back(&hole->Polygon());
	}
	if (appendCompoundPath(bag, rings, paint) >= 0) {
		++written;
	}
	for (const auto& hole : outer) {
		for (const auto& island : *hole) {
			emitTreePolys(*island, bag, paint, written);
		}
	}
}

} // namespace

bool applyPathBoolean(ecs::CPaths& bag, const std::vector<int>& indices, PathBooleanOp op,
					  float flattenTolMm) {
	if (indices.size() < 2) {
		return false;
	}
	for (int i : indices) {
		if (i < 0 || i >= static_cast<int>(bag.paths.size())) {
			return false;
		}
	}

	const PaintSnap paint = snapPaint(bag, indices.front());

	// Compound inputs keep each subpath as its own ring; NonZero matches how
	// fills present (SVG default), so letter counters survive the boolean.
	PathsD subjects = normalizedContoursD(bag, indices[0], flattenTolMm);
	PathsD clips;
	for (size_t k = 1; k < indices.size(); ++k) {
		auto rings = normalizedContoursD(bag, indices[k], flattenTolMm);
		clips.insert(clips.end(), std::make_move_iterator(rings.begin()),
					 std::make_move_iterator(rings.end()));
	}
	if (subjects.empty() || clips.empty()) {
		return false;
	}

	Clipper2Lib::ClipperD clipper(3);
	clipper.AddSubject(subjects);
	clipper.AddClip(clips);
	Clipper2Lib::PolyTreeD tree;
	if (!clipper.Execute(toClipType(op), FillRule::NonZero, tree)) {
		return false;
	}
	if (tree.Count() == 0 && op == PathBooleanOp::Unite) {
		PathsD all = subjects;
		all.insert(all.end(), clips.begin(), clips.end());
		Clipper2Lib::ClipperD retry(3);
		retry.AddSubject(all);
		tree.Clear();
		if (!retry.Execute(ClipType::Union, FillRule::NonZero, tree)) {
			return false;
		}
	}
	if (tree.Count() == 0) {
		return false;
	}

	std::vector<int> doomed = indices;
	std::sort(doomed.begin(), doomed.end(), std::greater<int>());
	doomed.erase(std::unique(doomed.begin(), doomed.end()), doomed.end());
	for (int i : doomed) {
		deletePath(bag, i);
	}

	int written = 0;
	for (const auto& outer : tree) {
		emitTreePolys(*outer, bag, paint, written);
	}
	return written > 0;
}

} // namespace pathEdit
} // namespace rigkit
