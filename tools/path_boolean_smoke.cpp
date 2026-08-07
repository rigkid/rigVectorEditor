#include "CPaths.h"
#include "PathBooleanOps.h"
#include "PathEditOps.h"
#include "PathFlatten.h"
#include "SoftMaskOps.h"

#include <cmath>
#include <cstdio>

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
		a += static_cast<double>(poly[j].x) * poly[i].y -
			 static_cast<double>(poly[i].x) * poly[j].y;
	}
	return static_cast<float>(std::abs(a) * 0.5);
}

} // namespace

int main() {
	rigkit::ecs::CPaths bag;
	appendRect(bag, 0.f, 0.f, 40.f, 30.f);
	appendRect(bag, 20.f, 10.f, 60.f, 40.f);

	if (!rigkit::pathEdit::applyPathBoolean(bag, {0, 1}, rigkit::pathEdit::PathBooleanOp::Unite)) {
		std::printf("path_boolean_smoke FAIL unite\n");
		return 1;
	}
	if (bag.paths.empty() || bag.paths.size() > 2) {
		std::printf("path_boolean_smoke FAIL path count %zu\n", bag.paths.size());
		return 1;
	}

	float area = 0.f;
	for (const auto& path : bag.paths) {
		area += polyArea(rigkit::plot::flattenPath(path, 0.25f));
	}
	// Two 40x30 rects overlapping 20x20 → union ~2000
	if (area < 1800.f || area > 2200.f) {
		std::printf("path_boolean_smoke FAIL area=%.2f\n", area);
		return 1;
	}

	// Soft-mask: small content rect inside a larger circular mask.
	rigkit::ecs::CPaths maskBag;
	appendRect(maskBag, 40.f, 40.f, 60.f, 60.f);
	const int circ = rigkit::pathEdit::appendFilledCircle(maskBag, {50.f, 50.f}, 40.f);
	if (circ < 0) {
		std::printf("path_boolean_smoke FAIL circle\n");
		return 1;
	}
	const auto mask = rigkit::plot::flattenPath(maskBag.paths[static_cast<size_t>(circ)], 0.5f);
	if (!rigkit::pathEdit::pointInPolygon({50.f, 50.f}, mask) ||
		rigkit::pathEdit::pointInPolygon({5.f, 5.f}, mask)) {
		std::printf("path_boolean_smoke FAIL pointInPolygon\n");
		return 1;
	}
	// Interior samples of the small rect (outline verts alone can sit on edges).
	std::vector<glm::vec2> content;
	for (float y = 42.f; y <= 58.f; y += 4.f) {
		for (float x = 42.f; x <= 58.f; x += 4.f) {
			content.push_back({x, y});
		}
	}
	const float cov = rigkit::pathEdit::maskCoverageRatio(content, mask, false);
	if (cov < 0.9f) {
		std::printf("path_boolean_smoke FAIL mask coverage=%.3f (expected inside)\n", cov);
		return 1;
	}
	const float covInv = rigkit::pathEdit::maskCoverageRatio(content, mask, true);
	if (covInv > 0.1f) {
		std::printf("path_boolean_smoke FAIL invert coverage=%.3f\n", covInv);
		return 1;
	}

	std::printf("path_boolean_smoke OK paths=%zu area=%.1f cov=%.2f\n", bag.paths.size(), area,
				cov);
	return 0;
}
