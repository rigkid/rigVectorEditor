/**
 * @brief Smoke: selection bounds, marquee hits, pickHitAcrossLayers, and segmentHitT.
 */
#include "CPathEditSelection.h"
#include "CPaths.h"
#include "PathTools.h"
#include "SelectionBounds.h"
#include "ecs/MEcs.h"

#include <cmath>
#include <cstdio>

static int fail(const char* msg) {
	std::fprintf(stderr, "path_tools_smoke FAIL: %s\n", msg);
	return 1;
}

int main() {
	rigkit::MEcs ecs;
	auto layer = ecs.createEntity("layer");
	rigkit::ecs::CPaths bag;
	using Cmd = rigkit::ecs::CPath::Cmd;
	rigkit::ecs::CPath a;
	a.commands.push_back(rigkit::ecs::CPath::Command{Cmd::MoveTo, {0.f, 0.f}});
	a.commands.push_back(rigkit::ecs::CPath::Command{Cmd::LineTo, {10.f, 0.f}});
	a.commands.push_back(rigkit::ecs::CPath::Command{Cmd::LineTo, {10.f, 10.f}});
	bag.paths.push_back(std::move(a));
	rigkit::ecs::CPath b;
	b.commands.push_back(rigkit::ecs::CPath::Command{Cmd::MoveTo, {20.f, 20.f}});
	b.commands.push_back(rigkit::ecs::CPath::Command{Cmd::LineTo, {30.f, 30.f}});
	bag.paths.push_back(std::move(b));
	ecs.addComponent<rigkit::ecs::CPaths>(layer, bag);

	rigkit::ecs::CPathEditSelection sel;
	sel.selectOnly(0, 0);
	sel.togglePath(0, 1);
	const auto bb = rigkit::artboards::selectionBounds(ecs, {layer}, sel);
	if (!bb.valid || bb.minX > 0.1f || bb.maxX < 29.f || bb.maxY < 29.f) {
		return fail("selection bounds");
	}
	const auto bagBb = rigkit::artboards::selectionBoundsOfBag(bag, sel, 0);
	if (!bagBb.valid || std::abs(bagBb.minX - bb.minX) > 1e-4f ||
		std::abs(bagBb.maxX - bb.maxX) > 1e-4f) {
		return fail("selectionBoundsOfBag");
	}

	const auto hits = rigkit::artboards::marqueeHitsBag(bag, 0, {-1.f, -1.f}, {11.f, 11.f});
	if (hits.size() != 1 || hits[0].pathIndex != 0) {
		return fail("marqueeHitsBag rect");
	}

	// Hidden stamp paths (includeStamps=false) must not be picked or marqueed.
	{
		rigkit::ecs::CPaths stampBag;
		rigkit::ecs::CPath die;
		die.commands.push_back(rigkit::ecs::CPath::Command{Cmd::MoveTo, {0.f, 0.f}});
		die.commands.push_back(rigkit::ecs::CPath::Command{Cmd::LineTo, {10.f, 0.f}});
		die.commands.push_back(rigkit::ecs::CPath::Command{Cmd::LineTo, {10.f, 10.f}});
		die.commands.push_back(rigkit::ecs::CPath::Command{Cmd::Close, {}});
		stampBag.paths.push_back(std::move(die));
		stampBag.pathStampStep.push_back(0);
		auto stampLayer = ecs.createEntity("stamp_layer");
		ecs.addComponent<rigkit::ecs::CPaths>(stampLayer, stampBag);

		int outL = -1;
		int outP = -1;
		int outC = -1;
		rigkit::ecs::PathEditPart outPart = rigkit::ecs::PathEditPart::None;
		if (rigkit::artboards::pickHitAcrossLayers(ecs, {stampLayer}, {5.f, 0.f}, 2.f, outL, outP,
												   outC, outPart, false, false)) {
			return fail("pickHitAcrossLayers hit hidden stamp");
		}
		if (!rigkit::artboards::pickHitAcrossLayers(ecs, {stampLayer}, {5.f, 0.f}, 2.f, outL, outP,
													outC, outPart, false, true) ||
			outP != 0) {
			return fail("pickHitAcrossLayers missed visible stamp");
		}
		const auto hiddenMarquee = rigkit::artboards::marqueeHits(ecs, {stampLayer}, {-1.f, -1.f},
																  {11.f, 11.f}, 0.5f, false, false);
		if (!hiddenMarquee.empty()) {
			return fail("marqueeHits hit hidden stamp");
		}
		const auto shownMarquee = rigkit::artboards::marqueeHits(ecs, {stampLayer}, {-1.f, -1.f},
																 {11.f, 11.f}, 0.5f, false, true);
		if (shownMarquee.size() != 1 || shownMarquee[0].pathIndex != 0) {
			return fail("marqueeHits missed visible stamp");
		}
	}

	const float t = rigkit::artboards::segmentHitT(bag.paths[0], 1, {5.f, 0.f});
	if (t < 0.4f || t > 0.6f) {
		return fail("segmentHitT midpoint");
	}

	std::printf("path_tools_smoke OK\n");
	return 0;
}
