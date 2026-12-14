#include "CPaths.h"
#include "PathEditOps.h"
#include "PathFlatten.h"
#include "PathOffsetOps.h"

#include <cmath>
#include <cstdio>
#include <vector>

namespace {

void appendRect(rigkit::ecs::CPaths& bag, float x0, float y0, float x1, float y1) {
	using Cmd = rigkit::ecs::CPath::Cmd;
	rigkit::ecs::CPath path;
	path.commands.push_back({Cmd::MoveTo, {x0, y0}, {}, {}});
	path.commands.push_back({Cmd::LineTo, {x1, y0}, {}, {}});
	path.commands.push_back({Cmd::LineTo, {x1, y1}, {}, {}});
	path.commands.push_back({Cmd::LineTo, {x0, y1}, {}, {}});
	path.commands.push_back({Cmd::Close, {}, {}, {}});
	const int idx = static_cast<int>(bag.paths.size());
	bag.paths.push_back(std::move(path));
	rigkit::pathEdit::setPathFillColor(bag, idx, {0.2f, 0.4f, 0.9f, 1.f});
	rigkit::pathEdit::setPathStroked(bag, idx, false);
}

float polyArea(const std::vector<glm::vec2>& poly) {
	if (poly.size() < 3) {
		return 0.f;
	}
	double a = 0.0;
	for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
		a +=
			static_cast<double>(poly[j].x) * poly[i].y - static_cast<double>(poly[i].x) * poly[j].y;
	}
	return static_cast<float>(std::abs(a) * 0.5);
}

float bagArea(const rigkit::ecs::CPaths& bag) {
	float area = 0.f;
	for (const auto& path : bag.paths) {
		for (const auto& ring : rigkit::path::flattenPathContours(path, 0.25f)) {
			area += polyArea(ring);
		}
	}
	return area;
}

} // namespace

int main() {
	using rigkit::pathEdit::applyPathOffset;
	using rigkit::pathEdit::insetPolygons;
	using rigkit::pathEdit::JoinStyle;

	{
		// 40 x 30 rect outset 2 mm → ~44 x 34, area ~1496.
		rigkit::ecs::CPaths bag;
		appendRect(bag, 0.f, 0.f, 40.f, 30.f);
		const auto written = applyPathOffset(bag, {0}, 2.f, JoinStyle::Miter, 2.f, 0.25f, false);
		if (written.size() != 1 || bag.paths.size() != 1) {
			std::printf("path_offset_smoke FAIL outset count %zu written %zu\n", bag.paths.size(),
						written.size());
			return 1;
		}
		const float area = bagArea(bag);
		if (area < 1450.f || area > 1550.f) {
			std::printf("path_offset_smoke FAIL outset area=%.2f\n", area);
			return 1;
		}
	}

	{
		rigkit::ecs::CPaths bag;
		appendRect(bag, 0.f, 0.f, 40.f, 30.f);
		const auto written = applyPathOffset(bag, {0}, -2.f, JoinStyle::Miter, 2.f, 0.25f, false);
		if (written.size() != 1 || bag.paths.size() != 1) {
			std::printf("path_offset_smoke FAIL inset count\n");
			return 1;
		}
		const float area = bagArea(bag);
		if (area < 900.f || area > 1000.f) {
			std::printf("path_offset_smoke FAIL inset area=%.2f\n", area);
			return 1;
		}
	}

	{
		rigkit::ecs::CPaths bag;
		appendRect(bag, 0.f, 0.f, 40.f, 30.f);
		const auto written = applyPathOffset(bag, {0}, 2.f, JoinStyle::Round, 2.f, 0.25f, true);
		if (written.size() != 1 || bag.paths.size() != 2) {
			std::printf("path_offset_smoke FAIL keep original %zu\n", bag.paths.size());
			return 1;
		}
	}

	{
		const std::vector<glm::vec2> tiny{{0.f, 0.f}, {1.f, 0.f}, {1.f, 1.f}, {0.f, 1.f}};
		const auto rings = insetPolygons({tiny}, 2.f, false, 0.1f);
		if (!rings.empty()) {
			std::printf("path_offset_smoke FAIL consumed shape still has %zu rings\n",
						rings.size());
			return 1;
		}
	}

	{
		const std::vector<glm::vec2> square{{0.f, 0.f}, {10.f, 0.f}, {10.f, 10.f}, {0.f, 10.f}};
		const auto bevel = insetPolygons({square}, -2.f, false, 0.1f, JoinStyle::Bevel);
		if (bevel.empty()) {
			std::printf("path_offset_smoke FAIL bevel empty\n");
			return 1;
		}
	}

	{
		// Miter rect stays a polygon - fit should keep LineTos, not a point cloud.
		rigkit::ecs::CPaths bag;
		appendRect(bag, 0.f, 0.f, 40.f, 30.f);
		applyPathOffset(bag, {0}, 2.f, JoinStyle::Miter, 2.f, 0.25f, false);
		int lines = 0;
		int cubics = 0;
		for (const auto& c : bag.paths[0].commands) {
			if (c.type == rigkit::ecs::CPath::Cmd::LineTo) {
				++lines;
			}
			if (c.type == rigkit::ecs::CPath::Cmd::CubicTo) {
				++cubics;
			}
		}
		if (lines < 3 || bag.paths[0].commands.size() > 12) {
			std::printf("path_offset_smoke FAIL miter fit lines=%d cubics=%d cmds=%zu\n", lines,
						cubics, bag.paths[0].commands.size());
			return 1;
		}
	}

	{
		// Round joins produce an arc at each corner - fit must emit cubics and
		// far fewer commands than the Clipper polyline.
		rigkit::ecs::CPaths bag;
		appendRect(bag, 0.f, 0.f, 40.f, 30.f);
		const auto rings = rigkit::pathEdit::offsetPathRings(bag.paths[0], false, 3.f,
															 JoinStyle::Round, 2.f, 0.12f);
		size_t polyPts = 0;
		for (const auto& r : rings) {
			polyPts += r.size();
		}
		applyPathOffset(bag, {0}, 3.f, JoinStyle::Round, 2.f, 0.12f, false);
		int cubics = 0;
		int lines = 0;
		for (const auto& c : bag.paths[0].commands) {
			if (c.type == rigkit::ecs::CPath::Cmd::CubicTo) {
				++cubics;
			}
			if (c.type == rigkit::ecs::CPath::Cmd::LineTo) {
				++lines;
			}
		}
		const size_t cmds = bag.paths[0].commands.size();
		if (cubics < 1 || cmds >= polyPts) {
			std::printf("path_offset_smoke FAIL round fit cubics=%d lines=%d cmds=%zu poly=%zu\n",
						cubics, lines, cmds, polyPts);
			return 1;
		}
	}

	std::printf("path_offset_smoke OK\n");
	return 0;
}
