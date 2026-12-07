#include "PathFillRegions.h"

#include "PathFlatten.h"
#include "clipper2/clipper.h"
#include "earcut.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace rigkit {
namespace pathEdit {
namespace {

using Clipper2Lib::FillRule;
using Clipper2Lib::PathD;
using Clipper2Lib::PathsD;
using Clipper2Lib::PolyPathD;

PathD toPathD(const std::vector<glm::vec2>& poly) {
	PathD out;
	out.reserve(poly.size());
	for (const auto& p : poly) {
		out.emplace_back(p.x, p.y);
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

FillRule toClipperRule(PathFillRule rule) {
	return rule == PathFillRule::EvenOdd ? FillRule::EvenOdd : FillRule::NonZero;
}

std::vector<glm::vec2> ringToVec2(const PathD& ring) {
	std::vector<glm::vec2> out;
	out.reserve(ring.size());
	for (const auto& p : ring) {
		out.emplace_back(static_cast<float>(p.x), static_cast<float>(p.y));
	}
	return out;
}

/// Triangulate one outer ring with its hole children; recurse into islands.
void emitOuter(const PolyPathD& outer, FillMesh& mesh) {
	using EarPoint = std::array<double, 2>;
	std::vector<std::vector<EarPoint>> polygon;
	polygon.reserve(1 + outer.Count());

	auto pushRing = [&](const PathD& ring) {
		std::vector<EarPoint> ear;
		ear.reserve(ring.size());
		for (const auto& p : ring) {
			ear.push_back({p.x, p.y});
		}
		polygon.push_back(std::move(ear));
		mesh.rings.push_back(ringToVec2(ring));
	};

	pushRing(outer.Polygon());
	for (const auto& hole : outer) {
		pushRing(hole->Polygon());
	}

	const auto base = static_cast<uint32_t>(mesh.vertices.size());
	for (const auto& ring : polygon) {
		for (const auto& p : ring) {
			mesh.vertices.emplace_back(static_cast<float>(p[0]), static_cast<float>(p[1]));
		}
	}
	const auto indices = mapbox::earcut<uint32_t>(polygon);
	mesh.indices.reserve(mesh.indices.size() + indices.size());
	for (uint32_t i : indices) {
		mesh.indices.push_back(base + i);
	}

	// Islands: outers nested inside this outer's holes.
	for (const auto& hole : outer) {
		for (const auto& island : *hole) {
			emitOuter(*island, mesh);
		}
	}
}

} // namespace

std::vector<std::vector<glm::vec2>> fillRegions(const ecs::CPath& path, float flattenTolMm,
												PathFillRule rule) {
	std::vector<std::vector<glm::vec2>> result;
	auto contours = path::flattenPathContours(path, flattenTolMm > 0.f ? flattenTolMm : 0.5f);
	PathsD subjects;
	for (const auto& c : contours) {
		auto pd = toPathD(c);
		if (pd.size() >= 3) {
			subjects.push_back(std::move(pd));
		}
	}
	if (subjects.empty()) {
		return result;
	}
	PathsD solved = Clipper2Lib::Union(subjects, toClipperRule(rule), 3);
	for (const auto& poly : solved) {
		// Clipper: positive Area = outer, negative = hole. Only paint outers  -
		// holes stay transparent (real counters), never filled or paper-punched.
		if (Clipper2Lib::Area(poly) <= 0.0) {
			continue;
		}
		std::vector<glm::vec2> out;
		out.reserve(poly.size());
		for (const auto& p : poly) {
			out.emplace_back(static_cast<float>(p.x), static_cast<float>(p.y));
		}
		if (out.size() >= 3) {
			result.push_back(std::move(out));
		}
	}
	return result;
}

std::vector<std::vector<glm::vec2>> dashContours(
	const std::vector<std::vector<glm::vec2>>& contours, const std::vector<float>& dash,
	float dashOffsetMm) {
	if (dash.empty()) {
		return contours;
	}
	std::vector<float> pat;
	pat.reserve(dash.size() * 2);
	float sum = 0.f;
	for (float v : dash) {
		if (!std::isfinite(v) || v < 0.f) {
			return contours;
		}
		pat.push_back(v);
		sum += v;
	}
	if (sum <= 1e-6f) {
		return contours;
	}
	if ((pat.size() & 1u) != 0u) {
		pat.insert(pat.end(), pat.begin(), pat.end());
		sum *= 2.f;
	}

	float startOff = std::fmod(dashOffsetMm, sum);
	if (startOff < 0.f) {
		startOff += sum;
	}

	constexpr size_t kMaxDashPolylinesPerContour = 8192;
	std::vector<std::vector<glm::vec2>> out;

	for (const auto& c : contours) {
		if (c.size() < 2) {
			continue;
		}
		size_t idx = 0;
		float rem = pat[0];
		float skip = startOff;
		while (skip > 1e-7f) {
			if (skip < rem) {
				rem -= skip;
				skip = 0.f;
			} else {
				skip -= rem;
				idx = (idx + 1) % pat.size();
				rem = pat[idx];
			}
		}

		std::vector<glm::vec2> cur;
		size_t emitted = 0;
		auto flushCur = [&]() {
			if (cur.size() >= 2) {
				out.push_back(std::move(cur));
				++emitted;
			}
			cur.clear();
		};

		for (size_t k = 0; k + 1 < c.size() && emitted < kMaxDashPolylinesPerContour; ++k) {
			glm::vec2 a = c[k];
			const glm::vec2 b = c[k + 1];
			const glm::vec2 ab = b - a;
			float segLen = glm::length(ab);
			if (segLen <= 1e-7f) {
				continue;
			}
			const glm::vec2 dir = ab / segLen;
			float pos = 0.f;

			while (pos < segLen - 1e-7f && emitted < kMaxDashPolylinesPerContour) {
				const bool on = (idx & 1u) == 0u;
				if (rem <= 1e-7f) {
					if (on && pat[idx] <= 1e-7f) {
						// Zero-length dash ("dot"): emit a tiny segment so round/square
						// caps and hairlines render a visible dot.
						const glm::vec2 pt = a + dir * pos;
						out.push_back({pt, pt + dir * 1e-3f});
						++emitted;
					} else if (on) {
						flushCur();
					}
					idx = (idx + 1) % pat.size();
					rem = pat[idx];
					continue;
				}
				const float step = std::min(rem, segLen - pos);
				const glm::vec2 p0 = a + dir * pos;
				const glm::vec2 p1 = a + dir * (pos + step);
				if (on) {
					if (cur.empty()) {
						cur.push_back(p0);
					}
					cur.push_back(p1);
				}
				pos += step;
				rem -= step;
				if (rem <= 1e-7f) {
					if (on) {
						flushCur();
					}
					idx = (idx + 1) % pat.size();
					rem = pat[idx];
				}
			}
		}
		flushCur();
	}
	return out;
}

FillMesh strokeMesh(const ecs::CPath& path, const StrokeStyle& style, float flattenTolMm) {
	FillMesh mesh;
	if (style.widthMm <= 0.f) {
		return mesh;
	}
	auto contours = path::flattenPathContours(path, flattenTolMm > 0.f ? flattenTolMm : 0.5f);
	bool dashed = false;
	for (float v : style.dash) {
		if (v > 0.f) {
			dashed = true;
			break;
		}
	}
	if (dashed) {
		contours = dashContours(contours, style.dash, style.dashOffsetMm);
	}

	PathsD closed;
	PathsD open;
	for (const auto& c : contours) {
		if (c.size() < 2) {
			continue;
		}
		const bool isClosed = !dashed && c.size() >= 4 && glm::length(c.front() - c.back()) < 1e-5f;
		PathD pd;
		pd.reserve(c.size());
		for (const auto& p : c) {
			pd.emplace_back(p.x, p.y);
		}
		if (isClosed) {
			pd.pop_back(); // Clipper closed paths repeat no point.
			closed.push_back(std::move(pd));
		} else {
			open.push_back(std::move(pd));
		}
	}

	Clipper2Lib::JoinType joinType = Clipper2Lib::JoinType::Miter;
	if (style.join == 1) {
		joinType = Clipper2Lib::JoinType::Bevel;
	} else if (style.join == 2) {
		joinType = Clipper2Lib::JoinType::Round;
	}

	Clipper2Lib::EndType openEnd = Clipper2Lib::EndType::Butt;
	if (style.cap == 1) {
		openEnd = Clipper2Lib::EndType::Square;
	} else if (style.cap == 2) {
		openEnd = Clipper2Lib::EndType::Round;
	}

	const double miter =
		std::max(1.0, static_cast<double>(style.miterLimit > 0.f ? style.miterLimit : 4.f));
	const double half = static_cast<double>(style.widthMm) * 0.5;
	PathsD bands;
	if (!closed.empty()) {
		auto b = Clipper2Lib::InflatePaths(closed, half, joinType, Clipper2Lib::EndType::Joined,
										   miter, 3);
		bands.insert(bands.end(), b.begin(), b.end());
	}
	if (!open.empty()) {
		auto b = Clipper2Lib::InflatePaths(open, half, joinType, openEnd, miter, 3);
		bands.insert(bands.end(), b.begin(), b.end());
	}
	if (bands.empty()) {
		return mesh;
	}

	Clipper2Lib::ClipperD clipper(3);
	clipper.AddSubject(bands);
	Clipper2Lib::PolyTreeD tree;
	if (!clipper.Execute(Clipper2Lib::ClipType::Union, FillRule::NonZero, tree)) {
		return mesh;
	}
	for (const auto& outer : tree) {
		emitOuter(*outer, mesh);
	}
	return mesh;
}

FillMesh strokeMesh(const ecs::CPath& path, float widthMm, float flattenTolMm) {
	StrokeStyle style;
	style.widthMm = widthMm;
	return strokeMesh(path, style, flattenTolMm);
}

FillMesh fillMesh(const ecs::CPath& path, float flattenTolMm, PathFillRule rule) {
	FillMesh mesh;
	auto contours = path::flattenPathContours(path, flattenTolMm > 0.f ? flattenTolMm : 0.5f);
	PathsD subjects;
	for (const auto& c : contours) {
		auto pd = toPathD(c);
		if (pd.size() >= 3) {
			subjects.push_back(std::move(pd));
		}
	}
	if (subjects.empty()) {
		return mesh;
	}
	Clipper2Lib::ClipperD clipper(3);
	clipper.AddSubject(subjects);
	Clipper2Lib::PolyTreeD tree;
	if (!clipper.Execute(Clipper2Lib::ClipType::Union, toClipperRule(rule), tree)) {
		return mesh;
	}
	for (const auto& outer : tree) {
		emitOuter(*outer, mesh);
	}
	return mesh;
}

FillMesh fillMeshClippedToRect(const ecs::CPath& path, float x, float y, float w, float h,
							   float flattenTolMm, PathFillRule rule) {
	FillMesh mesh;
	if (!(w > 0.f) || !(h > 0.f)) {
		return mesh;
	}
	auto contours = path::flattenPathContours(path, flattenTolMm > 0.f ? flattenTolMm : 0.5f);
	PathsD subjects;
	for (const auto& c : contours) {
		auto pd = toPathD(c);
		if (pd.size() >= 3) {
			subjects.push_back(std::move(pd));
		}
	}
	if (subjects.empty()) {
		return mesh;
	}
	PathD clip;
	clip.emplace_back(x, y);
	clip.emplace_back(x + w, y);
	clip.emplace_back(x + w, y + h);
	clip.emplace_back(x, y + h);
	Clipper2Lib::ClipperD clipper(3);
	clipper.AddSubject(subjects);
	clipper.AddClip({clip});
	Clipper2Lib::PolyTreeD tree;
	if (!clipper.Execute(Clipper2Lib::ClipType::Intersection, toClipperRule(rule), tree)) {
		return mesh;
	}
	for (const auto& outer : tree) {
		emitOuter(*outer, mesh);
	}
	return mesh;
}

} // namespace pathEdit
} // namespace rigkit
