#include "PathBooleanOps.h"

#include "PathEditOps.h"
#include "PathFlatten.h"
#include "clipper2/clipper.h"

#include <algorithm>
#include <cmath>
#include <utility>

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
	uint8_t strokeCap = 0;
	uint8_t strokeJoin = 0;
	float miterLimit = 4.f;
	std::vector<float> dash;
	float dashOffset = 0.f;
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
	s.strokeCap = bag.strokeCap(i);
	s.strokeJoin = bag.strokeJoin(i);
	s.miterLimit = bag.miterLimit(i);
	if (i < bag.pathDash.size()) {
		s.dash = bag.pathDash[i];
	}
	s.dashOffset = bag.dashOffset(i);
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
	setPathStrokeCap(bag, pathIndex, s.strokeCap);
	setPathStrokeJoin(bag, pathIndex, s.strokeJoin);
	setPathMiterLimit(bag, pathIndex, s.miterLimit);
	setPathDash(bag, pathIndex, s.dash, s.dashOffset);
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

int appendCompoundPath(ecs::CPaths& bag, const std::vector<const PathD*>& rings,
					   const PaintSnap& paint) {
	ecs::CPath path;
	for (const PathD* ring : rings) {
		if (!ring || ring->size() < 3) {
			continue;
		}
		path.commands.push_back(
			{ecs::CPath::Cmd::MoveTo,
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

int emitTree(const Clipper2Lib::PolyTreeD& tree, ecs::CPaths& bag, const PaintSnap& paint) {
	int written = 0;
	for (const auto& outer : tree) {
		emitTreePolys(*outer, bag, paint, written);
	}
	return written;
}

bool booleanTree(const PathsD& subjects, const PathsD& clips, ClipType type,
				 Clipper2Lib::PolyTreeD& tree) {
	if (subjects.empty()) {
		return false;
	}
	Clipper2Lib::ClipperD clipper(3);
	clipper.AddSubject(subjects);
	if (!clips.empty()) {
		clipper.AddClip(clips);
	}
	tree.Clear();
	return clipper.Execute(type, FillRule::NonZero, tree) && tree.Count() > 0;
}

PathsD booleanPaths(const PathsD& subjects, const PathsD& clips, ClipType type) {
	PathsD out;
	if (subjects.empty()) {
		return out;
	}
	Clipper2Lib::ClipperD clipper(3);
	clipper.AddSubject(subjects);
	if (!clips.empty()) {
		clipper.AddClip(clips);
	}
	clipper.Execute(type, FillRule::NonZero, out);
	return out;
}

PathsD unionPaths(const PathsD& a, const PathsD& b) {
	if (a.empty()) {
		return b;
	}
	if (b.empty()) {
		return a;
	}
	return booleanPaths(a, b, ClipType::Union);
}

void deleteIndices(ecs::CPaths& bag, std::vector<int> doomed) {
	std::sort(doomed.begin(), doomed.end(), std::greater<int>());
	doomed.erase(std::unique(doomed.begin(), doomed.end()), doomed.end());
	for (int i : doomed) {
		deletePath(bag, i);
	}
}

bool emitPathsFlat(ecs::CPaths& bag, const PathsD& paths, const PaintSnap& paint) {
	int written = 0;
	for (const auto& ring : paths) {
		if (ring.size() < 3) {
			continue;
		}
		const PathD* ptr = &ring;
		if (appendCompoundPath(bag, {ptr}, paint) >= 0) {
			++written;
		}
	}
	return written > 0;
}

bool shapeMode(ecs::CPaths& bag, const std::vector<int>& indices, PathBooleanOp op,
			   float flattenTolMm) {
	const bool minusBack = op == PathBooleanOp::MinusBack;
	const int subjectIdx = minusBack ? indices.back() : indices.front();
	const PaintSnap paint = snapPaint(bag, minusBack ? indices.front() : subjectIdx);

	PathsD subjects = normalizedContoursD(bag, subjectIdx, flattenTolMm);
	PathsD clips;
	for (int idx : indices) {
		if (idx == subjectIdx) {
			continue;
		}
		auto rings = normalizedContoursD(bag, idx, flattenTolMm);
		clips.insert(clips.end(), std::make_move_iterator(rings.begin()),
					 std::make_move_iterator(rings.end()));
	}
	if (subjects.empty() || clips.empty()) {
		return false;
	}

	ClipType type = ClipType::Union;
	switch (op) {
	case PathBooleanOp::Unite:
		type = ClipType::Union;
		break;
	case PathBooleanOp::MinusFront:
	case PathBooleanOp::MinusBack:
		type = ClipType::Difference;
		break;
	case PathBooleanOp::Intersect:
		type = ClipType::Intersection;
		break;
	case PathBooleanOp::Exclude:
		type = ClipType::Xor;
		break;
	default:
		return false;
	}

	Clipper2Lib::PolyTreeD tree;
	if (!booleanTree(subjects, clips, type, tree)) {
		if (op == PathBooleanOp::Unite) {
			PathsD all = subjects;
			all.insert(all.end(), clips.begin(), clips.end());
			Clipper2Lib::ClipperD retry(3);
			retry.AddSubject(all);
			tree.Clear();
			if (!retry.Execute(ClipType::Union, FillRule::NonZero, tree) || tree.Count() == 0) {
				return false;
			}
		} else {
			return false;
		}
	}

	deleteIndices(bag, indices);
	return emitTree(tree, bag, paint) > 0;
}

/** Split existing faces by a cutter; returns non-empty pieces. */
std::vector<PathsD> splitFacesBy(const std::vector<PathsD>& faces, const PathsD& cutter) {
	std::vector<PathsD> next;
	if (cutter.empty()) {
		return faces;
	}
	PathsD covered;
	for (const auto& face : faces) {
		if (face.empty()) {
			continue;
		}
		PathsD outside = booleanPaths(face, cutter, ClipType::Difference);
		PathsD inside = booleanPaths(face, cutter, ClipType::Intersection);
		if (!outside.empty()) {
			next.push_back(std::move(outside));
		}
		if (!inside.empty()) {
			next.push_back(std::move(inside));
			covered = unionPaths(covered, face);
		}
	}
	PathsD novel = booleanPaths(cutter, covered, ClipType::Difference);
	if (!novel.empty()) {
		next.push_back(std::move(novel));
	}
	if (faces.empty() && !cutter.empty()) {
		next.push_back(cutter);
	}
	return next;
}

bool divideLike(ecs::CPaths& bag, const std::vector<int>& indices, float flattenTolMm,
				const PaintSnap& paint) {
	std::vector<PathsD> faces;
	for (int idx : indices) {
		PathsD rings = normalizedContoursD(bag, idx, flattenTolMm);
		if (rings.empty()) {
			continue;
		}
		if (faces.empty()) {
			faces.push_back(std::move(rings));
		} else {
			faces = splitFacesBy(faces, rings);
		}
	}
	if (faces.empty()) {
		return false;
	}
	deleteIndices(bag, indices);
	int written = 0;
	for (const auto& face : faces) {
		if (emitPathsFlat(bag, face, paint)) {
			++written;
		}
	}
	return written > 0;
}

bool trimMerge(ecs::CPaths& bag, const std::vector<int>& indices, float flattenTolMm,
			   const PaintSnap& paint, bool mergeAfter) {
	// Selection order: first = back, last = front. Keep visible part of each
	// path (path − union of all more-front peers).
	std::vector<PathsD> kept;
	for (size_t i = 0; i < indices.size(); ++i) {
		PathsD self = normalizedContoursD(bag, indices[i], flattenTolMm);
		if (self.empty()) {
			continue;
		}
		PathsD front;
		for (size_t j = i + 1; j < indices.size(); ++j) {
			auto rings = normalizedContoursD(bag, indices[j], flattenTolMm);
			front = unionPaths(front, rings);
		}
		PathsD visible = front.empty() ? self : booleanPaths(self, front, ClipType::Difference);
		if (!visible.empty()) {
			kept.push_back(std::move(visible));
		}
	}
	if (kept.empty()) {
		return false;
	}
	deleteIndices(bag, indices);
	if (mergeAfter) {
		PathsD merged;
		for (auto& k : kept) {
			merged = unionPaths(merged, k);
		}
		Clipper2Lib::PolyTreeD tree;
		Clipper2Lib::ClipperD clipper(3);
		clipper.AddSubject(merged);
		if (!clipper.Execute(ClipType::Union, FillRule::NonZero, tree) || tree.Count() == 0) {
			return emitPathsFlat(bag, merged, paint);
		}
		return emitTree(tree, bag, paint) > 0;
	}
	int written = 0;
	for (const auto& k : kept) {
		if (emitPathsFlat(bag, k, paint)) {
			++written;
		}
	}
	return written > 0;
}

bool cropOp(ecs::CPaths& bag, const std::vector<int>& indices, float flattenTolMm) {
	const int top = indices.back();
	const PaintSnap paint = snapPaint(bag, indices.front());
	PathsD mask = normalizedContoursD(bag, top, flattenTolMm);
	if (mask.empty()) {
		return false;
	}
	PathsD subjects;
	for (size_t i = 0; i + 1 < indices.size(); ++i) {
		auto rings = normalizedContoursD(bag, indices[i], flattenTolMm);
		subjects.insert(subjects.end(), std::make_move_iterator(rings.begin()),
						std::make_move_iterator(rings.end()));
	}
	if (subjects.empty()) {
		return false;
	}
	Clipper2Lib::PolyTreeD tree;
	if (!booleanTree(subjects, mask, ClipType::Intersection, tree)) {
		return false;
	}
	deleteIndices(bag, indices);
	return emitTree(tree, bag, paint) > 0;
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

	switch (op) {
	case PathBooleanOp::Unite:
	case PathBooleanOp::MinusFront:
	case PathBooleanOp::Intersect:
	case PathBooleanOp::Exclude:
	case PathBooleanOp::MinusBack:
		return shapeMode(bag, indices, op, flattenTolMm);
	case PathBooleanOp::Divide:
	case PathBooleanOp::Outline:
		return divideLike(bag, indices, flattenTolMm, paint);
	case PathBooleanOp::Trim:
		return trimMerge(bag, indices, flattenTolMm, paint, false);
	case PathBooleanOp::Merge:
		return trimMerge(bag, indices, flattenTolMm, paint, true);
	case PathBooleanOp::Crop:
		return cropOp(bag, indices, flattenTolMm);
	}
	return false;
}

} // namespace pathEdit
} // namespace rigkit
