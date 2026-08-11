#include "CPaths.h"
#include "PathAlignOps.h"
#include "PathBounds.h"
#include "PathEditOps.h"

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
}

} // namespace

int main() {
	using rigkit::pathEdit::AlignFrame;
	using rigkit::pathEdit::PathAlignOp;

	{
		rigkit::ecs::CPaths bag;
		appendRect(bag, 40.f, 10.f, 60.f, 30.f);
		appendRect(bag, 80.f, 50.f, 110.f, 70.f);
		AlignFrame frame{40.f, 10.f, 110.f, 70.f}; // selection union
		if (!rigkit::pathEdit::applyPathAlign(bag, {0, 1}, PathAlignOp::Left, frame)) {
			std::printf("path_align_smoke FAIL align selection left\n");
			return 1;
		}
		const auto a = rigkit::plot::boundsOfPath(bag.paths[0]);
		const auto b = rigkit::plot::boundsOfPath(bag.paths[1]);
		if (std::abs(a.minX - 40.f) > 0.1f || std::abs(b.minX - 40.f) > 0.1f) {
			std::printf("path_align_smoke FAIL left edges %.2f %.2f\n", a.minX, b.minX);
			return 1;
		}
	}

	{
		rigkit::ecs::CPaths bag;
		appendRect(bag, 40.f, 10.f, 60.f, 30.f);
		appendRect(bag, 80.f, 50.f, 110.f, 70.f);
		AlignFrame artboard{0.f, 0.f, 200.f, 100.f};
		if (!rigkit::pathEdit::applyPathAlign(bag, {0, 1}, PathAlignOp::Left, artboard)) {
			std::printf("path_align_smoke FAIL align artboard left\n");
			return 1;
		}
		const auto a = rigkit::plot::boundsOfPath(bag.paths[0]);
		const auto b = rigkit::plot::boundsOfPath(bag.paths[1]);
		if (std::abs(a.minX) > 0.1f || std::abs(b.minX) > 0.1f) {
			std::printf("path_align_smoke FAIL artboard left %.2f %.2f\n", a.minX, b.minX);
			return 1;
		}
	}

	std::printf("path_align_smoke OK\n");
	return 0;
}
