#include "PathEditOps.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include "PathEllipticArc.h"
#include "PathFlatten.h"

namespace rigkit {
namespace pathEdit {
namespace {

void translateCommand(ecs::CPath::Command& c, const glm::vec2& delta) {
	if (c.type == ecs::CPath::Cmd::Close) {
		return;
	}
	c.p += delta;
	if (c.type == ecs::CPath::Cmd::CubicTo || c.type == ecs::CPath::Cmd::QuadTo) {
		c.c1 += delta;
	}
	if (c.type == ecs::CPath::Cmd::CubicTo) {
		c.c2 += delta;
	}
}

void eraseParallel(ecs::CPaths& bag, size_t index) {
	auto eraseAt = [index](auto& vec) {
		if (index < vec.size()) {
			vec.erase(vec.begin() + static_cast<std::ptrdiff_t>(index));
		}
	};
	eraseAt(bag.pathColors);
	eraseAt(bag.pathFilled);
	eraseAt(bag.pathStroked);
	eraseAt(bag.pathStrokeColors);
	eraseAt(bag.pathStrokeWidths);
	eraseAt(bag.pathFillPaint);
	eraseAt(bag.pathStrokePaint);
	eraseAt(bag.pathFillStyle);
	eraseAt(bag.pathZOffsets);
	eraseAt(bag.pathTravel);
	eraseAt(bag.pathNoPickup);
	eraseAt(bag.pathStampStep);
	eraseAt(bag.pathLiteral);
	eraseAt(bag.pathNoFlip);
	eraseAt(bag.path3d);
	eraseAt(bag.pathFilletOutMm);
	eraseAt(bag.pathFilletInMm);
	eraseAt(bag.pathFillRule);
	eraseAt(bag.pathDash);
	eraseAt(bag.pathDashOffset);
	eraseAt(bag.pathStrokeCap);
	eraseAt(bag.pathStrokeJoin);
	eraseAt(bag.pathMiterLimit);
	eraseAt(bag.pathClipId);
	eraseAt(bag.pathId);
}

bool validPath(const ecs::CPaths& bag, int pathIndex) {
	return pathIndex >= 0 && pathIndex < static_cast<int>(bag.paths.size());
}

bool validCmd(const ecs::CPath& path, int commandIndex) {
	return commandIndex >= 0 && commandIndex < static_cast<int>(path.commands.size());
}

glm::vec2 prevEndpoint(const ecs::CPath& path, int commandIndex) {
	for (int i = commandIndex - 1; i >= 0; --i) {
		const auto& c = path.commands[static_cast<size_t>(i)];
		if (c.type != ecs::CPath::Cmd::Close) {
			return c.p;
		}
	}
	return {};
}

bool isSegmentCmd(ecs::CPath::Cmd type) {
	return type != ecs::CPath::Cmd::MoveTo && type != ecs::CPath::Cmd::Close;
}

/** @brief First command of the contour containing @p commandIndex (its MoveTo, or 0). */
int contourBegin(const ecs::CPath& path, int commandIndex) {
	int b = commandIndex;
	while (b > 0 && path.commands[static_cast<size_t>(b)].type != ecs::CPath::Cmd::MoveTo) {
		--b;
	}
	return b;
}

/** @brief Index of the contour's Close, or -1 when the contour is open. */
int contourClose(const ecs::CPath& path, int commandIndex) {
	const int n = static_cast<int>(path.commands.size());
	for (int i = commandIndex; i < n; ++i) {
		const auto type = path.commands[static_cast<size_t>(i)].type;
		if (type == ecs::CPath::Cmd::Close) {
			return i;
		}
		if (i > commandIndex && type == ecs::CPath::Cmd::MoveTo) {
			return -1;
		}
	}
	return -1;
}

/**
 * @brief Segment ending at the start anchor of @p commandIndex.
 * @details On a closed contour the first segment wraps to the last one before Close.
 * @return Command index, or -1 when the contour is open at that side.
 */
int segmentBefore(const ecs::CPath& path, int commandIndex) {
	if (commandIndex > 0 &&
		isSegmentCmd(path.commands[static_cast<size_t>(commandIndex - 1)].type)) {
		return commandIndex - 1;
	}
	const int close = contourClose(path, commandIndex);
	if (close > 0 && isSegmentCmd(path.commands[static_cast<size_t>(close - 1)].type)) {
		return close - 1;
	}
	return -1;
}

/**
 * @brief Segment starting at the end anchor of @p commandIndex.
 * @details On a closed contour the last segment wraps to the first one after MoveTo.
 * @return Command index, or -1 when the contour is open at that side.
 */
int segmentAfter(const ecs::CPath& path, int commandIndex) {
	const int n = static_cast<int>(path.commands.size());
	if (commandIndex + 1 >= n) {
		return -1;
	}
	const auto nextType = path.commands[static_cast<size_t>(commandIndex + 1)].type;
	if (isSegmentCmd(nextType)) {
		return commandIndex + 1;
	}
	if (nextType == ecs::CPath::Cmd::Close) {
		const int begin = contourBegin(path, commandIndex);
		const int first =
			begin +
			(path.commands[static_cast<size_t>(begin)].type == ecs::CPath::Cmd::MoveTo ? 1 : 0);
		if (first < n && isSegmentCmd(path.commands[static_cast<size_t>(first)].type)) {
			return first;
		}
	}
	return -1;
}

float dist2(const glm::vec2& a, const glm::vec2& b) {
	const float dx = a.x - b.x;
	const float dy = a.y - b.y;
	return dx * dx + dy * dy;
}

/** @brief Rotate @p handle around @p anchor onto the nearest 45-degree ray, keeping length. */
glm::vec2 snapTo45(const glm::vec2& anchor, const glm::vec2& handle) {
	const glm::vec2 v = handle - anchor;
	const float len = glm::length(v);
	if (len < 1e-6f) {
		return handle;
	}
	constexpr float kStep = 0.78539816339f; // pi / 4
	const float ang = std::round(std::atan2(v.y, v.x) / kStep) * kStep;
	return anchor + len * glm::vec2{std::cos(ang), std::sin(ang)};
}

glm::vec2 cubicAt(const glm::vec2& p0, const glm::vec2& c1, const glm::vec2& c2,
				  const glm::vec2& p1, float t) {
	const float u = 1.f - t;
	return u * u * u * p0 + 3.f * u * u * t * c1 + 3.f * u * t * t * c2 + t * t * t * p1;
}

void splitCubic(const glm::vec2& p0, const glm::vec2& c1, const glm::vec2& c2, const glm::vec2& p1,
				float t, glm::vec2& a1, glm::vec2& a2, glm::vec2& mid, glm::vec2& b1,
				glm::vec2& b2) {
	const glm::vec2 p01 = glm::mix(p0, c1, t);
	const glm::vec2 p12 = glm::mix(c1, c2, t);
	const glm::vec2 p23 = glm::mix(c2, p1, t);
	a1 = p01;
	const glm::vec2 p012 = glm::mix(p01, p12, t);
	const glm::vec2 p123 = glm::mix(p12, p23, t);
	a2 = p012;
	mid = glm::mix(p012, p123, t);
	b1 = p123;
	b2 = p23;
}

float distToSegment2(const glm::vec2& p, const glm::vec2& a, const glm::vec2& b, float& outT) {
	const glm::vec2 ab = b - a;
	const float len2 = glm::dot(ab, ab);
	if (len2 < 1e-12f) {
		outT = 0.f;
		return dist2(p, a);
	}
	outT = std::clamp(glm::dot(p - a, ab) / len2, 0.f, 1.f);
	return dist2(p, a + ab * outT);
}

float distToCubic2(const glm::vec2& p, const glm::vec2& p0, const glm::vec2& c1,
				   const glm::vec2& c2, const glm::vec2& p1, float& outT) {
	float best = dist2(p, p0);
	outT = 0.f;
	constexpr int kSteps = 16;
	for (int i = 1; i <= kSteps; ++i) {
		const float t = static_cast<float>(i) / static_cast<float>(kSteps);
		const float d = dist2(p, cubicAt(p0, c1, c2, p1, t));
		if (d < best) {
			best = d;
			outT = t;
		}
	}
	return best;
}

float distToArc2(const glm::vec2& p, const glm::vec2& start, const ecs::CPath::Command& cmd,
				 float& outT) {
	std::vector<glm::vec2> pts;
	pts.push_back(start);
	path::flatten(path::fromCommand(start, cmd), 0.35f, pts);
	float best = dist2(p, start);
	outT = 0.f;
	const float n = pts.size() > 1 ? static_cast<float>(pts.size() - 1) : 1.f;
	for (size_t i = 1; i < pts.size(); ++i) {
		float tSeg = 0.f;
		const float d = distToSegment2(p, pts[i - 1], pts[i], tSeg);
		if (d < best) {
			best = d;
			outT = (static_cast<float>(i - 1) + tSeg) / n;
		}
	}
	return best;
}

} // namespace

bool translatePath(ecs::CPath& path, const glm::vec2& delta) {
	if (delta.x == 0.f && delta.y == 0.f) {
		return true;
	}
	for (auto& c : path.commands) {
		translateCommand(c, delta);
	}
	return true;
}

bool translatePath(ecs::CPaths& bag, int pathIndex, const glm::vec2& delta) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	return translatePath(bag.paths[static_cast<size_t>(pathIndex)], delta);
}

bool scalePath(ecs::CPath& path, const glm::vec2& originMm, float sx, float sy) {
	if (sx == 1.f && sy == 1.f) {
		return true;
	}
	auto scalePt = [&](glm::vec2& p) {
		p.x = originMm.x + (p.x - originMm.x) * sx;
		p.y = originMm.y + (p.y - originMm.y) * sy;
	};
	for (auto& c : path.commands) {
		if (c.type == ecs::CPath::Cmd::Close) {
			continue;
		}
		scalePt(c.p);
		if (c.type == ecs::CPath::Cmd::CubicTo || c.type == ecs::CPath::Cmd::QuadTo) {
			scalePt(c.c1);
		}
		if (c.type == ecs::CPath::Cmd::CubicTo) {
			scalePt(c.c2);
		}
		if (c.type == ecs::CPath::Cmd::ArcTo) {
			path::applyLinear(c, sx, 0.f, 0.f, sy);
		}
	}
	return true;
}

bool scalePath(ecs::CPaths& bag, int pathIndex, const glm::vec2& originMm, float sx, float sy) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	return scalePath(bag.paths[static_cast<size_t>(pathIndex)], originMm, sx, sy);
}

bool rotatePath(ecs::CPath& path, const glm::vec2& originMm, float radians) {
	if (radians == 0.f) {
		return true;
	}
	const float c = std::cos(radians);
	const float s = std::sin(radians);
	auto rotatePt = [&](glm::vec2& p) {
		const float dx = p.x - originMm.x;
		const float dy = p.y - originMm.y;
		p.x = originMm.x + dx * c - dy * s;
		p.y = originMm.y + dx * s + dy * c;
	};
	for (auto& cmd : path.commands) {
		if (cmd.type == ecs::CPath::Cmd::Close) {
			continue;
		}
		rotatePt(cmd.p);
		if (cmd.type == ecs::CPath::Cmd::CubicTo || cmd.type == ecs::CPath::Cmd::QuadTo) {
			rotatePt(cmd.c1);
		}
		if (cmd.type == ecs::CPath::Cmd::CubicTo) {
			rotatePt(cmd.c2);
		}
		if (cmd.type == ecs::CPath::Cmd::ArcTo) {
			path::applyLinear(cmd, c, s, -s, c);
		}
	}
	return true;
}

bool rotatePath(ecs::CPaths& bag, int pathIndex, const glm::vec2& originMm, float radians) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	return rotatePath(bag.paths[static_cast<size_t>(pathIndex)], originMm, radians);
}

bool deletePath(ecs::CPaths& bag, int pathIndex) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	const size_t index = static_cast<size_t>(pathIndex);
	bag.paths.erase(bag.paths.begin() + static_cast<std::ptrdiff_t>(index));
	eraseParallel(bag, index);
	return true;
}

bool nudgeCommand(ecs::CPath& path, int commandIndex, const glm::vec2& delta) {
	if (!validCmd(path, commandIndex)) {
		return false;
	}
	translateCommand(path.commands[static_cast<size_t>(commandIndex)], delta);
	return true;
}

bool nudgeCommand(ecs::CPaths& bag, int pathIndex, int commandIndex, const glm::vec2& delta) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	return nudgeCommand(bag.paths[static_cast<size_t>(pathIndex)], commandIndex, delta);
}

void clearPaths(ecs::CPaths& bag) {
	bag.clear();
}

int pickNearest(const ecs::CPaths& bag, const glm::vec2& mm, float maxDistMm,
				int* outCommandIndex) {
	int bestPath = -1;
	int bestCmd = -1;
	float bestD2 = maxDistMm * maxDistMm;
	for (int pi = 0; pi < static_cast<int>(bag.paths.size()); ++pi) {
		const auto& cmds = bag.paths[static_cast<size_t>(pi)].commands;
		for (int ci = 0; ci < static_cast<int>(cmds.size()); ++ci) {
			const auto& c = cmds[static_cast<size_t>(ci)];
			if (c.type == ecs::CPath::Cmd::Close) {
				continue;
			}
			const float d2 = dist2(c.p, mm);
			if (d2 <= bestD2) {
				bestD2 = d2;
				bestPath = pi;
				bestCmd = ci;
			}
		}
	}
	if (outCommandIndex) {
		*outCommandIndex = bestCmd;
	}
	return bestPath;
}

namespace {

/// Point-in-fill over the flattened contours; honors the path's fill rule.
bool pathContainsPoint(const ecs::CPath& path, const glm::vec2& mm, bool evenOdd) {
	const auto contours = plot::flattenPathContours(path, 0.25f);
	int winding = 0;
	int crossings = 0;
	for (const auto& ring : contours) {
		const size_t n = ring.size();
		if (n < 3) {
			continue;
		}
		for (size_t i = 0, j = n - 1; i < n; j = i++) {
			const glm::vec2& a = ring[j];
			const glm::vec2& b = ring[i];
			if ((a.y > mm.y) == (b.y > mm.y)) {
				continue;
			}
			const float x = a.x + (mm.y - a.y) * (b.x - a.x) / (b.y - a.y);
			if (x > mm.x) {
				++crossings;
				winding += (b.y > a.y) ? 1 : -1;
			}
		}
	}
	return evenOdd ? (crossings & 1) != 0 : winding != 0;
}

} // namespace

bool pickHit(const ecs::CPath& path, const glm::vec2& mm, float maxDistMm, int& outCommand,
			 ecs::PathEditPart& outPart) {
	ecs::CPaths bag;
	bag.paths.push_back(path);
	int pathIndex = -1;
	return pickHit(bag, mm, maxDistMm, pathIndex, outCommand, outPart, true);
}

bool pickHit(const ecs::CPaths& bag, const glm::vec2& mm, float maxDistMm, int& outPath,
			 int& outCommand, ecs::PathEditPart& outPart, bool includeTravels, bool includeStamps) {
	outPath = -1;
	outCommand = -1;
	outPart = ecs::PathEditPart::None;
	const float maxD2 = maxDistMm * maxDistMm;
	float bestD2 = maxD2;

	auto skipPath = [&](size_t idx) {
		if (!includeTravels && bag.isTravel(idx)) {
			return true;
		}
		if (!includeStamps && !bag.isTravel(idx) && bag.stampStep(idx) >= 0) {
			return true;
		}
		return false;
	};

	auto consider = [&](int pi, int ci, ecs::PathEditPart part, float d2) {
		if (d2 <= bestD2) {
			bestD2 = d2;
			outPath = pi;
			outCommand = ci;
			outPart = part;
		}
	};

	// Pass 1: points (endpoints and controls) win over segments.
	for (int pi = 0; pi < static_cast<int>(bag.paths.size()); ++pi) {
		if (skipPath(static_cast<size_t>(pi))) {
			continue;
		}
		const auto& cmds = bag.paths[static_cast<size_t>(pi)].commands;
		for (int ci = 0; ci < static_cast<int>(cmds.size()); ++ci) {
			const auto& c = cmds[static_cast<size_t>(ci)];
			if (c.type == ecs::CPath::Cmd::Close) {
				continue;
			}
			consider(pi, ci, ecs::PathEditPart::Endpoint, dist2(c.p, mm));
			if (c.type == ecs::CPath::Cmd::CubicTo || c.type == ecs::CPath::Cmd::QuadTo) {
				consider(pi, ci, ecs::PathEditPart::Control1, dist2(c.c1, mm));
			}
			if (c.type == ecs::CPath::Cmd::CubicTo) {
				consider(pi, ci, ecs::PathEditPart::Control2, dist2(c.c2, mm));
			}
		}
	}
	if (outPart != ecs::PathEditPart::None) {
		return true;
	}

	// Pass 2: segments.
	bestD2 = maxD2;
	for (int pi = 0; pi < static_cast<int>(bag.paths.size()); ++pi) {
		if (skipPath(static_cast<size_t>(pi))) {
			continue;
		}
		const auto& path = bag.paths[static_cast<size_t>(pi)];
		const auto& cmds = path.commands;
		for (int ci = 0; ci < static_cast<int>(cmds.size()); ++ci) {
			const auto& c = cmds[static_cast<size_t>(ci)];
			if (c.type == ecs::CPath::Cmd::MoveTo || c.type == ecs::CPath::Cmd::Close) {
				continue;
			}
			const glm::vec2 p0 = prevEndpoint(path, ci);
			float t = 0.f;
			float d2 = maxD2 + 1.f;
			if (c.type == ecs::CPath::Cmd::LineTo) {
				d2 = distToSegment2(mm, p0, c.p, t);
			} else if (c.type == ecs::CPath::Cmd::CubicTo) {
				d2 = distToCubic2(mm, p0, c.c1, c.c2, c.p, t);
			} else if (c.type == ecs::CPath::Cmd::QuadTo) {
				const glm::vec2 c1 = p0 + (2.f / 3.f) * (c.c1 - p0);
				const glm::vec2 c2 = c.p + (2.f / 3.f) * (c.c1 - c.p);
				d2 = distToCubic2(mm, p0, c1, c2, c.p, t);
			} else if (c.type == ecs::CPath::Cmd::ArcTo) {
				d2 = distToArc2(mm, p0, c, t);
			}
			if (d2 <= bestD2) {
				bestD2 = d2;
				outPath = pi;
				outCommand = ci;
				outPart = ecs::PathEditPart::Segment;
			}
		}
	}
	if (outPart != ecs::PathEditPart::None) {
		return true;
	}

	// Pass 3: interior of filled paths, topmost (highest index) first.
	// Points and segments keep priority so anchor editing stays precise.
	for (int pi = static_cast<int>(bag.paths.size()) - 1; pi >= 0; --pi) {
		if (!bag.isFilled(static_cast<size_t>(pi)) || skipPath(static_cast<size_t>(pi))) {
			continue;
		}
		if (pathContainsPoint(bag.paths[static_cast<size_t>(pi)], mm,
							  bag.isEvenOdd(static_cast<size_t>(pi)))) {
			outPath = pi;
			outCommand = -1;
			outPart = ecs::PathEditPart::Fill;
			return true;
		}
	}
	return false;
}

bool moveHit(ecs::CPath& path, int commandIndex, ecs::PathEditPart part, const glm::vec2& delta,
			 bool mirrorHandles, bool snapAngle45) {
	if (delta.x == 0.f && delta.y == 0.f) {
		return true;
	}
	if (part == ecs::PathEditPart::Fill) {
		// Fill hits carry no command; drag the whole path.
		for (auto& cmd : path.commands) {
			translateCommand(cmd, delta);
		}
		return true;
	}
	if (!validCmd(path, commandIndex)) {
		return false;
	}
	auto& c = path.commands[static_cast<size_t>(commandIndex)];
	if (c.type == ecs::CPath::Cmd::Close) {
		return false;
	}

	if (part == ecs::PathEditPart::None || part == ecs::PathEditPart::Segment) {
		translateCommand(c, delta);
		return true;
	}
	if (part == ecs::PathEditPart::Endpoint) {
		// The dragged anchor is c.p. Its handles are this segment's c2
		// (incoming) and the next segment's c1 (outgoing). c.c1 hangs off the
		// previous anchor and must stay put - same topology as the smooth-pair
		// mirroring below.
		const glm::vec2 oldP = c.p;
		c.p += delta;
		if (c.type == ecs::CPath::Cmd::CubicTo) {
			c.c2 += delta;
		}
		const int n = static_cast<int>(path.commands.size());
		const auto nextType = commandIndex + 1 < n
								  ? path.commands[static_cast<size_t>(commandIndex + 1)].type
								  : ecs::CPath::Cmd::Close;
		if (commandIndex + 1 < n && isSegmentCmd(nextType)) {
			auto& a = path.commands[static_cast<size_t>(commandIndex + 1)];
			if (a.type == ecs::CPath::Cmd::CubicTo || a.type == ecs::CPath::Cmd::QuadTo) {
				a.c1 += delta;
			}
		} else if (commandIndex + 1 < n && nextType == ecs::CPath::Cmd::Close) {
			// Closed contour stores the shared anchor twice. When they
			// coincide, keep the MoveTo twin and its outgoing handle in sync.
			const int begin = contourBegin(path, commandIndex);
			auto& m = path.commands[static_cast<size_t>(begin)];
			if (m.type == ecs::CPath::Cmd::MoveTo && dist2(m.p, oldP) < 1e-8f) {
				m.p += delta;
				if (begin + 1 < n) {
					auto& first = path.commands[static_cast<size_t>(begin + 1)];
					if (first.type == ecs::CPath::Cmd::CubicTo ||
						first.type == ecs::CPath::Cmd::QuadTo) {
						first.c1 += delta;
					}
				}
			}
		}
		if (c.type == ecs::CPath::Cmd::MoveTo) {
			// Dragging the contour start: sync the coincident last endpoint of
			// a closed contour and its incoming handle.
			const int close = contourClose(path, commandIndex);
			if (close > 0) {
				auto& last = path.commands[static_cast<size_t>(close - 1)];
				if (isSegmentCmd(last.type) && dist2(last.p, oldP) < 1e-8f) {
					last.p += delta;
					if (last.type == ecs::CPath::Cmd::CubicTo) {
						last.c2 += delta;
					}
				}
			}
		}
		return true;
	}
	// SVG command order: c1 hangs off the segment's start anchor, c2 off its
	// end anchor. A smooth pair therefore spans two neighboring segments that
	// share one anchor - never c1/c2 of the same command.
	if (part == ecs::PathEditPart::Control1) {
		if (c.type != ecs::CPath::Cmd::CubicTo && c.type != ecs::CPath::Cmd::QuadTo) {
			return false;
		}
		c.c1 += delta;
		const glm::vec2 c1Anchor = prevEndpoint(path, commandIndex);
		if (snapAngle45) {
			c.c1 = snapTo45(c1Anchor, c.c1);
		}
		if (mirrorHandles) {
			const int before = segmentBefore(path, commandIndex);
			if (before >= 0) {
				auto& b = path.commands[static_cast<size_t>(before)];
				if (b.type == ecs::CPath::Cmd::CubicTo) {
					// Illustrator smooth drag: partner stays collinear but
					// keeps its own length.
					const glm::vec2 dir = c.c1 - c1Anchor;
					const float len = glm::length(dir);
					if (len > 1e-6f) {
						b.c2 = c1Anchor - dir * (glm::length(b.c2 - c1Anchor) / len);
					}
				}
			}
		}
		return true;
	}
	if (part == ecs::PathEditPart::Control2) {
		if (c.type != ecs::CPath::Cmd::CubicTo) {
			return false;
		}
		c.c2 += delta;
		if (snapAngle45) {
			c.c2 = snapTo45(c.p, c.c2);
		}
		if (mirrorHandles) {
			const int after = segmentAfter(path, commandIndex);
			if (after >= 0) {
				auto& a = path.commands[static_cast<size_t>(after)];
				if (a.type == ecs::CPath::Cmd::CubicTo) {
					const glm::vec2 dir = c.c2 - c.p;
					const float len = glm::length(dir);
					if (len > 1e-6f) {
						a.c1 = c.p - dir * (glm::length(a.c1 - c.p) / len);
					}
				}
			}
		}
		return true;
	}
	return false;
}

bool moveHit(ecs::CPaths& bag, int pathIndex, int commandIndex, ecs::PathEditPart part,
			 const glm::vec2& delta, bool mirrorHandles, bool snapAngle45) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	return moveHit(bag.paths[static_cast<size_t>(pathIndex)], commandIndex, part, delta,
				   mirrorHandles, snapAngle45);
}

namespace {

/**
 * @brief Convert the segment at @p ci to CubicTo(s) without changing shape.
 * @details LineTo/QuadTo convert in place; ArcTo expands to several cubics.
 * @return Index of the cubic that ends at the segment's end anchor, or -1.
 */
int toCubicSegment(ecs::CPath& path, int ci) {
	auto& c = path.commands[static_cast<size_t>(ci)];
	const glm::vec2 p0 = prevEndpoint(path, ci);
	switch (c.type) {
	case ecs::CPath::Cmd::CubicTo:
		return ci;
	case ecs::CPath::Cmd::LineTo:
		c.type = ecs::CPath::Cmd::CubicTo;
		c.c1 = glm::mix(p0, c.p, 1.f / 3.f);
		c.c2 = glm::mix(p0, c.p, 2.f / 3.f);
		return ci;
	case ecs::CPath::Cmd::QuadTo: {
		// Degree elevation - the curve stays identical.
		const glm::vec2 q = c.c1;
		c.type = ecs::CPath::Cmd::CubicTo;
		c.c1 = p0 + (2.f / 3.f) * (q - p0);
		c.c2 = c.p + (2.f / 3.f) * (q - c.p);
		return ci;
	}
	case ecs::CPath::Cmd::ArcTo: {
		ecs::CPath cubics;
		path::appendCubics(path::fromCommand(p0, c), cubics);
		if (cubics.commands.empty()) {
			return -1;
		}
		path.commands.erase(path.commands.begin() + static_cast<std::ptrdiff_t>(ci));
		path.commands.insert(path.commands.begin() + static_cast<std::ptrdiff_t>(ci),
							 cubics.commands.begin(), cubics.commands.end());
		return ci + static_cast<int>(cubics.commands.size()) - 1;
	}
	default:
		return -1;
	}
}

/**
 * @brief Segments meeting at the anchor of @p ci (the command's end point).
 * @details A MoveTo on a closed contour resolves its coincident twin: incoming
 * is the last segment before Close. Either side is -1 when the contour is open
 * there. Same topology as moveHit: the anchor owns this segment's c2 and the
 * next segment's c1 - never c1 of its own segment.
 */
bool anchorSegments(const ecs::CPath& path, int ci, int& inIdx, int& outIdx) {
	inIdx = -1;
	outIdx = -1;
	const int n = static_cast<int>(path.commands.size());
	const auto& c = path.commands[static_cast<size_t>(ci)];
	if (c.type == ecs::CPath::Cmd::Close) {
		return false;
	}
	if (c.type == ecs::CPath::Cmd::MoveTo) {
		if (ci + 1 < n && isSegmentCmd(path.commands[static_cast<size_t>(ci + 1)].type)) {
			outIdx = ci + 1;
		}
		const int close = contourClose(path, ci);
		if (close > 0) {
			const auto& last = path.commands[static_cast<size_t>(close - 1)];
			if (isSegmentCmd(last.type) && dist2(last.p, c.p) < 1e-8f) {
				inIdx = close - 1;
			}
		}
		return inIdx >= 0 || outIdx >= 0;
	}
	inIdx = ci;
	outIdx = segmentAfter(path, ci);
	return true;
}

} // namespace

bool setEndpointSmooth(ecs::CPath& path, int commandIndex) {
	if (!validCmd(path, commandIndex)) {
		return false;
	}
	int inIdx = -1;
	int outIdx = -1;
	if (!anchorSegments(path, commandIndex, inIdx, outIdx)) {
		return false;
	}

	// Convert the incoming segment first, then re-resolve the outgoing one -
	// an arc expansion shifts every later index.
	if (inIdx >= 0) {
		inIdx = toCubicSegment(path, inIdx);
		if (inIdx < 0) {
			return false;
		}
		outIdx = segmentAfter(path, inIdx);
	}
	if (outIdx >= 0) {
		// The handle at our anchor sits on the FIRST cubic of an expansion.
		const int before = static_cast<int>(path.commands.size());
		if (toCubicSegment(path, outIdx) < 0) {
			return false;
		}
		const int grew = static_cast<int>(path.commands.size()) - before;
		if (grew > 0 && outIdx < inIdx) {
			inIdx += grew; // wrap-around: outgoing sits before incoming
		}
	}

	const bool hasIn = inIdx >= 0;
	const bool hasOut = outIdx >= 0;
	if (!hasIn && !hasOut) {
		return false;
	}
	const glm::vec2 p =
		hasIn ? path.commands[static_cast<size_t>(inIdx)].p : prevEndpoint(path, outIdx);
	const glm::vec2 pPrev = hasIn ? prevEndpoint(path, inIdx) : p;
	const glm::vec2 pNext = hasOut ? path.commands[static_cast<size_t>(outIdx)].p : p;

	// Tangent through the anchor: neighbor-to-neighbor chord (the classic
	// smooth), falling back to the single existing side.
	glm::vec2 dir = hasIn && hasOut ? pNext - pPrev : (hasIn ? p - pPrev : pNext - p);
	const float dirLen = glm::length(dir);
	if (dirLen < 1e-6f) {
		return false;
	}
	dir /= dirLen;

	// Only this anchor's handles move: incoming c2 and outgoing c1. c1 of the
	// incoming segment and c2 of the outgoing one belong to neighbor anchors.
	if (hasIn) {
		path.commands[static_cast<size_t>(inIdx)].c2 = p - dir * (glm::length(p - pPrev) / 3.f);
	}
	if (hasOut) {
		path.commands[static_cast<size_t>(outIdx)].c1 = p + dir * (glm::length(pNext - p) / 3.f);
	}
	return true;
}

bool setEndpointSmooth(ecs::CPaths& bag, int pathIndex, int commandIndex) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	return setEndpointSmooth(bag.paths[static_cast<size_t>(pathIndex)], commandIndex);
}

bool setEndpointCorner(ecs::CPath& path, int commandIndex) {
	if (!validCmd(path, commandIndex)) {
		return false;
	}
	int inIdx = -1;
	int outIdx = -1;
	if (!anchorSegments(path, commandIndex, inIdx, outIdx)) {
		return false;
	}

	bool changed = false;
	// Retract only this anchor's handles; neighbor anchors keep theirs. Lines
	// have no handle here; quads/arcs become cubics first so the anchor side
	// can retract without disturbing the far side.
	if (inIdx >= 0 && path.commands[static_cast<size_t>(inIdx)].type != ecs::CPath::Cmd::LineTo) {
		inIdx = toCubicSegment(path, inIdx);
		if (inIdx >= 0) {
			auto& cin = path.commands[static_cast<size_t>(inIdx)];
			cin.c2 = cin.p;
			changed = true;
			outIdx = segmentAfter(path, inIdx);
		}
	}
	if (outIdx >= 0 && path.commands[static_cast<size_t>(outIdx)].type != ecs::CPath::Cmd::LineTo) {
		const int outLast = toCubicSegment(path, outIdx);
		if (outLast >= 0) {
			auto& cout = path.commands[static_cast<size_t>(outIdx)];
			cout.c1 = prevEndpoint(path, outIdx);
			changed = true;
		}
	}
	return changed;
}

bool setEndpointCorner(ecs::CPaths& bag, int pathIndex, int commandIndex) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	return setEndpointCorner(bag.paths[static_cast<size_t>(pathIndex)], commandIndex);
}

bool endpointIsSmooth(const ecs::CPath& path, int commandIndex) {
	if (!validCmd(path, commandIndex)) {
		return false;
	}
	int inIdx = -1;
	int outIdx = -1;
	if (!anchorSegments(path, commandIndex, inIdx, outIdx)) {
		return false;
	}
	const glm::vec2 p = inIdx >= 0 ? path.commands[static_cast<size_t>(inIdx)].p
								   : path.commands[static_cast<size_t>(commandIndex)].p;
	if (inIdx >= 0) {
		const auto& cin = path.commands[static_cast<size_t>(inIdx)];
		if (cin.type == ecs::CPath::Cmd::QuadTo || cin.type == ecs::CPath::Cmd::ArcTo) {
			return true;
		}
		if (cin.type == ecs::CPath::Cmd::CubicTo && dist2(cin.c2, p) > 1e-8f) {
			return true;
		}
	}
	if (outIdx >= 0) {
		const auto& cout = path.commands[static_cast<size_t>(outIdx)];
		if (cout.type == ecs::CPath::Cmd::QuadTo || cout.type == ecs::CPath::Cmd::ArcTo) {
			return true;
		}
		if (cout.type == ecs::CPath::Cmd::CubicTo && dist2(cout.c1, p) > 1e-8f) {
			return true;
		}
	}
	return false;
}

bool toggleEndpointSmooth(ecs::CPath& path, int commandIndex) {
	return endpointIsSmooth(path, commandIndex) ? setEndpointCorner(path, commandIndex)
												: setEndpointSmooth(path, commandIndex);
}

bool toggleEndpointSmooth(ecs::CPaths& bag, int pathIndex, int commandIndex) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	return toggleEndpointSmooth(bag.paths[static_cast<size_t>(pathIndex)], commandIndex);
}

int insertOnSegment(ecs::CPath& path, int commandIndex, float t) {
	if (!validCmd(path, commandIndex)) {
		return -1;
	}
	auto& c = path.commands[static_cast<size_t>(commandIndex)];
	if (c.type == ecs::CPath::Cmd::MoveTo || c.type == ecs::CPath::Cmd::Close) {
		return -1;
	}
	t = std::clamp(t, 0.05f, 0.95f);
	const glm::vec2 p0 = prevEndpoint(path, commandIndex);

	ecs::CPath::Command left;
	ecs::CPath::Command right = c;

	if (c.type == ecs::CPath::Cmd::LineTo) {
		const glm::vec2 mid = glm::mix(p0, c.p, t);
		left.type = ecs::CPath::Cmd::LineTo;
		left.p = mid;
		right.type = ecs::CPath::Cmd::LineTo;
		right.p = c.p;
	} else if (c.type == ecs::CPath::Cmd::CubicTo) {
		glm::vec2 a1, a2, mid, b1, b2;
		splitCubic(p0, c.c1, c.c2, c.p, t, a1, a2, mid, b1, b2);
		left.type = ecs::CPath::Cmd::CubicTo;
		left.p = mid;
		left.c1 = a1;
		left.c2 = a2;
		right.type = ecs::CPath::Cmd::CubicTo;
		right.p = c.p;
		right.c1 = b1;
		right.c2 = b2;
	} else if (c.type == ecs::CPath::Cmd::QuadTo) {
		const glm::vec2 c1 = p0 + (2.f / 3.f) * (c.c1 - p0);
		const glm::vec2 c2 = c.p + (2.f / 3.f) * (c.c1 - c.p);
		glm::vec2 a1, a2, mid, b1, b2;
		splitCubic(p0, c1, c2, c.p, t, a1, a2, mid, b1, b2);
		left.type = ecs::CPath::Cmd::CubicTo;
		left.p = mid;
		left.c1 = a1;
		left.c2 = a2;
		right.type = ecs::CPath::Cmd::CubicTo;
		right.p = c.p;
		right.c1 = b1;
		right.c2 = b2;
	} else if (c.type == ecs::CPath::Cmd::ArcTo) {
		path::EllipticArc a0, a1;
		if (!path::split(path::fromCommand(p0, c), t, a0, a1)) {
			return -1;
		}
		left = path::makeArcTo(a0.end, a0.rx, a0.ry, a0.xRotDeg, a0.largeArc, a0.sweep);
		right = path::makeArcTo(a1.end, a1.rx, a1.ry, a1.xRotDeg, a1.largeArc, a1.sweep);
	} else {
		return -1;
	}

	path.commands[static_cast<size_t>(commandIndex)] = right;
	path.commands.insert(path.commands.begin() + static_cast<std::ptrdiff_t>(commandIndex), left);
	return commandIndex;
}

int insertOnSegment(ecs::CPaths& bag, int pathIndex, int commandIndex, float t) {
	if (!validPath(bag, pathIndex)) {
		return -1;
	}
	auto& path = bag.paths[static_cast<size_t>(pathIndex)];
	const int neu = insertOnSegment(path, commandIndex, t);
	if (neu < 0) {
		return -1;
	}

	// Keep pathZOffsets aligned: insert an interpolated depth at the new anchor.
	const size_t pi = static_cast<size_t>(pathIndex);
	if (pi < bag.pathZOffsets.size() && !bag.pathZOffsets[pi].empty()) {
		auto& z = bag.pathZOffsets[pi];
		size_t anchor = 0;
		for (int i = 0; i < commandIndex; ++i) {
			if (path.commands[static_cast<size_t>(i)].type != ecs::CPath::Cmd::Close) {
				++anchor;
			}
		}
		float zPrev = 0.f;
		float zNext = 0.f;
		if (anchor < z.size()) {
			zNext = z[anchor];
		} else if (!z.empty()) {
			zNext = z.back();
		}
		if (anchor > 0 && anchor - 1 < z.size()) {
			zPrev = z[anchor - 1];
		} else {
			zPrev = zNext;
		}
		const float zMid = zPrev + (zNext - zPrev) * t;
		if (anchor <= z.size()) {
			z.insert(z.begin() + static_cast<std::ptrdiff_t>(anchor), zMid);
		}
	}

	return neu;
}

bool deleteCommand(ecs::CPath& path, int commandIndex) {
	if (!validCmd(path, commandIndex)) {
		return false;
	}
	const auto type = path.commands[static_cast<size_t>(commandIndex)].type;
	if (type == ecs::CPath::Cmd::MoveTo) {
		int moveCount = 0;
		for (const auto& c : path.commands) {
			if (c.type == ecs::CPath::Cmd::MoveTo) {
				++moveCount;
			}
		}
		if (moveCount <= 1 && path.commands.size() > 1) {
			return false;
		}
	}
	if (path.commands.size() <= 1) {
		return false;
	}
	path.commands.erase(path.commands.begin() + static_cast<std::ptrdiff_t>(commandIndex));
	return true;
}

bool deleteCommand(ecs::CPaths& bag, int pathIndex, int commandIndex) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	auto& path = bag.paths[static_cast<size_t>(pathIndex)];
	if (!validCmd(path, commandIndex)) {
		return false;
	}
	const auto type = path.commands[static_cast<size_t>(commandIndex)].type;
	if (path.commands.size() <= 1) {
		return deletePath(bag, pathIndex);
	}

	// Drop the matching pathZOffsets entry (one per non-Close command).
	const size_t pi = static_cast<size_t>(pathIndex);
	if (pi < bag.pathZOffsets.size() && !bag.pathZOffsets[pi].empty() &&
		type != ecs::CPath::Cmd::Close) {
		size_t anchor = 0;
		for (int i = 0; i < commandIndex; ++i) {
			if (path.commands[static_cast<size_t>(i)].type != ecs::CPath::Cmd::Close) {
				++anchor;
			}
		}
		auto& z = bag.pathZOffsets[pi];
		if (anchor < z.size()) {
			z.erase(z.begin() + static_cast<std::ptrdiff_t>(anchor));
		}
	}

	return deleteCommand(path, commandIndex);
}

void ensurePaintSlot(ecs::CPaths& bag, size_t index) {
	// Grow only - never clobber existing fill/stroke (Properties calls this every frame).
	if (bag.pathFilled.size() <= index) {
		bag.pathFilled.resize(index + 1, 0);
	}
	if (bag.pathStroked.size() <= index) {
		bag.pathStroked.resize(index + 1, 1);
	}
	if (bag.pathColors.size() <= index) {
		bag.pathColors.resize(index + 1, glm::vec4{0.f, 0.f, 0.f, 1.f});
	}
	if (bag.pathStrokeColors.size() <= index) {
		bag.pathStrokeColors.resize(index + 1, glm::vec4{0.f, 0.f, 0.f, 1.f});
	}
	if (bag.pathStrokeWidths.size() <= index) {
		bag.pathStrokeWidths.resize(index + 1, 1.f);
	}
	if (bag.pathFillPaint.size() <= index) {
		bag.pathFillPaint.resize(index + 1, ecs::kPaintSolid);
	}
	if (bag.pathStrokePaint.size() <= index) {
		bag.pathStrokePaint.resize(index + 1, ecs::kPaintSolid);
	}
}

int duplicatePath(ecs::CPaths& bag, int pathIndex) {
	if (!validPath(bag, pathIndex)) {
		return -1;
	}
	const size_t src = static_cast<size_t>(pathIndex);
	// Read style through the accessors first - ensurePaintSlot pads with
	// editor defaults that can differ from the derived missing-slot meaning.
	const bool filled = bag.isFilled(src);
	const bool stroked = bag.isStroked(src);
	const glm::vec4 fillCol =
		src < bag.pathColors.size() ? bag.pathColors[src] : glm::vec4{0.f, 0.f, 0.f, 1.f};
	const glm::vec4 strokeCol = src < bag.pathStrokeColors.size() ? bag.pathStrokeColors[src]
																  : glm::vec4{0.f, 0.f, 0.f, 1.f};
	const float strokeW = bag.strokeWidth(src, 1.f);
	const int32_t fillPaint = bag.fillPaint(src);
	const int32_t strokePaint = bag.strokePaint(src);

	const size_t neu = bag.paths.size();
	bag.paths.push_back(bag.paths[src]);
	ensurePaintSlot(bag, neu);
	bag.pathFilled[neu] = filled ? 1 : 0;
	bag.pathStroked[neu] = stroked ? 1 : 0;
	bag.pathColors[neu] = fillCol;
	bag.pathStrokeColors[neu] = strokeCol;
	bag.pathStrokeWidths[neu] = strokeW;
	bag.pathFillPaint[neu] = fillPaint;
	bag.pathStrokePaint[neu] = strokePaint;

	// Sparse extras: copy only when the source slot exists; pad skipped slots
	// with the same value a missing slot means.
	auto copySparse = [src, neu](auto& vec, const auto& missing) {
		if (src < vec.size()) {
			if (vec.size() <= neu) {
				vec.resize(neu + 1, missing);
			}
			vec[neu] = vec[src];
		}
	};
	copySparse(bag.pathZOffsets, std::vector<float>{});
	copySparse(bag.pathTravel, static_cast<uint8_t>(0));
	copySparse(bag.pathLiteral, static_cast<uint8_t>(0));
	copySparse(bag.path3d, ecs::CPath3d{});
	copySparse(bag.pathFilletOutMm, -1.f);
	copySparse(bag.pathFilletInMm, -1.f);
	copySparse(bag.pathFillRule, static_cast<uint8_t>(0));
	copySparse(bag.pathDash, std::vector<float>{});
	copySparse(bag.pathDashOffset, 0.f);
	copySparse(bag.pathStrokeCap, static_cast<uint8_t>(0));
	copySparse(bag.pathStrokeJoin, static_cast<uint8_t>(0));
	copySparse(bag.pathMiterLimit, 4.f);
	copySparse(bag.pathClipId, std::string{});
	return static_cast<int>(neu);
}

bool swapPaths(ecs::CPaths& bag, int a, int b) {
	if (!validPath(bag, a) || !validPath(bag, b) || a == b) {
		return false;
	}
	const size_t ia = static_cast<size_t>(a);
	const size_t ib = static_cast<size_t>(b);
	std::swap(bag.paths[ia], bag.paths[ib]);

	// Read core paint through the accessors first - ensurePaintSlot pads with
	// editor defaults that can differ from the derived missing-slot meaning.
	const bool fa = bag.isFilled(ia);
	const bool fb = bag.isFilled(ib);
	const bool sa = bag.isStroked(ia);
	const bool sb = bag.isStroked(ib);
	const glm::vec4 kBlack{0.f, 0.f, 0.f, 1.f};
	const glm::vec4 ca = ia < bag.pathColors.size() ? bag.pathColors[ia] : kBlack;
	const glm::vec4 cb = ib < bag.pathColors.size() ? bag.pathColors[ib] : kBlack;
	const glm::vec4 sca = ia < bag.pathStrokeColors.size() ? bag.pathStrokeColors[ia] : kBlack;
	const glm::vec4 scb = ib < bag.pathStrokeColors.size() ? bag.pathStrokeColors[ib] : kBlack;
	const float wa = bag.strokeWidth(ia, 1.f);
	const float wb = bag.strokeWidth(ib, 1.f);
	const int32_t fpa = bag.fillPaint(ia);
	const int32_t fpb = bag.fillPaint(ib);
	const int32_t spa = bag.strokePaint(ia);
	const int32_t spb = bag.strokePaint(ib);
	ensurePaintSlot(bag, std::max(ia, ib));
	bag.pathFilled[ia] = fb ? 1 : 0;
	bag.pathFilled[ib] = fa ? 1 : 0;
	bag.pathStroked[ia] = sb ? 1 : 0;
	bag.pathStroked[ib] = sa ? 1 : 0;
	bag.pathColors[ia] = cb;
	bag.pathColors[ib] = ca;
	bag.pathStrokeColors[ia] = scb;
	bag.pathStrokeColors[ib] = sca;
	bag.pathStrokeWidths[ia] = wb;
	bag.pathStrokeWidths[ib] = wa;
	bag.pathFillPaint[ia] = fpb;
	bag.pathFillPaint[ib] = fpa;
	bag.pathStrokePaint[ia] = spb;
	bag.pathStrokePaint[ib] = spa;

	// Sparse extras: touch only when a slot exists; pad skipped slots with the
	// same value a missing slot means, then swap.
	auto swapSparse = [ia, ib](auto& vec, const auto& missing) {
		if (ia >= vec.size() && ib >= vec.size()) {
			return;
		}
		if (vec.size() <= std::max(ia, ib)) {
			vec.resize(std::max(ia, ib) + 1, missing);
		}
		std::swap(vec[ia], vec[ib]);
	};
	swapSparse(bag.pathFillStyle, ecs::kFillStyleNone);
	swapSparse(bag.pathZOffsets, std::vector<float>{});
	swapSparse(bag.pathTravel, static_cast<uint8_t>(0));
	swapSparse(bag.pathNoPickup, static_cast<uint8_t>(0));
	swapSparse(bag.pathLiteral, static_cast<uint8_t>(0));
	swapSparse(bag.pathNoFlip, static_cast<uint8_t>(0));
	swapSparse(bag.path3d, ecs::CPath3d{});
	swapSparse(bag.pathFilletOutMm, -1.f);
	swapSparse(bag.pathFilletInMm, -1.f);
	swapSparse(bag.pathFillRule, static_cast<uint8_t>(0));
	swapSparse(bag.pathDash, std::vector<float>{});
	swapSparse(bag.pathDashOffset, 0.f);
	swapSparse(bag.pathStrokeCap, static_cast<uint8_t>(0));
	swapSparse(bag.pathStrokeJoin, static_cast<uint8_t>(0));
	swapSparse(bag.pathMiterLimit, 4.f);
	swapSparse(bag.pathClipId, std::string{});
	swapSparse(bag.pathId, std::string{});
	return true;
}

int beginPath(ecs::CPaths& bag, const glm::vec2& mm) {
	ecs::CPath path;
	path.commands.push_back({ecs::CPath::Cmd::MoveTo, mm, {}, {}});
	const int index = static_cast<int>(bag.paths.size());
	bag.paths.push_back(std::move(path));
	ensurePaintSlot(bag, static_cast<size_t>(index));
	return index;
}

bool appendLineTo(ecs::CPaths& bag, int pathIndex, const glm::vec2& mm) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	auto& cmds = bag.paths[static_cast<size_t>(pathIndex)].commands;
	if (cmds.empty() || cmds.back().type == ecs::CPath::Cmd::Close) {
		return false;
	}
	cmds.push_back({ecs::CPath::Cmd::LineTo, mm, {}, {}});
	return true;
}

bool appendCubicTo(ecs::CPaths& bag, int pathIndex, const glm::vec2& c1, const glm::vec2& c2,
				   const glm::vec2& end) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	auto& cmds = bag.paths[static_cast<size_t>(pathIndex)].commands;
	if (cmds.empty() || cmds.back().type == ecs::CPath::Cmd::Close) {
		return false;
	}
	cmds.push_back({ecs::CPath::Cmd::CubicTo, end, c1, c2});
	return true;
}

bool pathStartPoint(const ecs::CPaths& bag, int pathIndex, glm::vec2& out) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	for (const auto& c : bag.paths[static_cast<size_t>(pathIndex)].commands) {
		if (c.type == ecs::CPath::Cmd::MoveTo) {
			out = c.p;
			return true;
		}
	}
	return false;
}

bool closePath(ecs::CPaths& bag, int pathIndex) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	auto& cmds = bag.paths[static_cast<size_t>(pathIndex)].commands;
	if (cmds.size() < 2) {
		return false;
	}
	if (cmds.back().type == ecs::CPath::Cmd::Close) {
		return true;
	}
	cmds.push_back({ecs::CPath::Cmd::Close, {}, {}, {}});
	return true;
}

bool ensurePathPaintSlots(ecs::CPaths& bag, int pathIndex) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	ensurePaintSlot(bag, static_cast<size_t>(pathIndex));
	return true;
}

bool setPathFilled(ecs::CPaths& bag, int pathIndex, bool filled) {
	if (!ensurePathPaintSlots(bag, pathIndex)) {
		return false;
	}
	bag.pathFilled[static_cast<size_t>(pathIndex)] = filled ? 1 : 0;
	return true;
}

bool setPathStroked(ecs::CPaths& bag, int pathIndex, bool stroked) {
	if (!ensurePathPaintSlots(bag, pathIndex)) {
		return false;
	}
	bag.pathStroked[static_cast<size_t>(pathIndex)] = stroked ? 1 : 0;
	return true;
}

bool setPathFillColor(ecs::CPaths& bag, int pathIndex, const glm::vec4& rgba) {
	if (!ensurePathPaintSlots(bag, pathIndex)) {
		return false;
	}
	const size_t i = static_cast<size_t>(pathIndex);
	bag.pathColors[i] = rgba;
	bag.pathFillPaint[i] = ecs::kPaintSolid;
	bag.pathFilled[i] = 1;
	return true;
}

bool setPathStrokeColor(ecs::CPaths& bag, int pathIndex, const glm::vec4& rgba) {
	if (!ensurePathPaintSlots(bag, pathIndex)) {
		return false;
	}
	const size_t i = static_cast<size_t>(pathIndex);
	bag.pathStrokeColors[i] = rgba;
	bag.pathStrokePaint[i] = ecs::kPaintSolid;
	bag.pathStroked[i] = 1;
	return true;
}

bool setPathStrokeWidth(ecs::CPaths& bag, int pathIndex, float widthMm) {
	if (!ensurePathPaintSlots(bag, pathIndex)) {
		return false;
	}
	bag.pathStrokeWidths[static_cast<size_t>(pathIndex)] = std::max(0.f, widthMm);
	return true;
}

bool setPathStrokeCap(ecs::CPaths& bag, int pathIndex, uint8_t cap) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	const size_t i = static_cast<size_t>(pathIndex);
	const uint8_t clamped = cap <= 2 ? cap : 0;
	if (bag.pathStrokeCap.size() <= i) {
		if (clamped == 0) {
			return true;
		}
		bag.pathStrokeCap.resize(i + 1, 0);
	}
	bag.pathStrokeCap[i] = clamped;
	return true;
}

bool setPathStrokeJoin(ecs::CPaths& bag, int pathIndex, uint8_t join) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	const size_t i = static_cast<size_t>(pathIndex);
	const uint8_t clamped = join <= 2 ? join : 0;
	if (bag.pathStrokeJoin.size() <= i) {
		if (clamped == 0) {
			return true;
		}
		bag.pathStrokeJoin.resize(i + 1, 0);
	}
	bag.pathStrokeJoin[i] = clamped;
	return true;
}

bool setPathMiterLimit(ecs::CPaths& bag, int pathIndex, float miterLimit) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	const size_t i = static_cast<size_t>(pathIndex);
	const float clamped = std::max(1.f, miterLimit);
	if (bag.pathMiterLimit.size() <= i) {
		if (std::abs(clamped - 4.f) <= 1e-6f) {
			return true;
		}
		bag.pathMiterLimit.resize(i + 1, 4.f);
	}
	bag.pathMiterLimit[i] = clamped;
	return true;
}

bool setPathDash(ecs::CPaths& bag, int pathIndex, const std::vector<float>& dash,
				 float dashOffsetMm) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	const size_t i = static_cast<size_t>(pathIndex);
	if (bag.pathDash.size() <= i) {
		if (!dash.empty()) {
			bag.pathDash.resize(i + 1);
		}
	}
	if (i < bag.pathDash.size()) {
		bag.pathDash[i] = dash;
	}
	if (bag.pathDashOffset.size() <= i) {
		if (std::abs(dashOffsetMm) > 1e-6f) {
			bag.pathDashOffset.resize(i + 1, 0.f);
		}
	}
	if (i < bag.pathDashOffset.size()) {
		bag.pathDashOffset[i] = dashOffsetMm;
	}
	return true;
}

namespace {

size_t nonCloseAnchorCount(const ecs::CPath& path) {
	size_t n = 0;
	for (const auto& c : path.commands) {
		if (c.type != ecs::CPath::Cmd::Close) {
			++n;
		}
	}
	return n;
}

size_t commandToAnchor(const ecs::CPath& path, int commandIndex) {
	size_t anchor = 0;
	for (int i = 0; i < commandIndex; ++i) {
		if (path.commands[static_cast<size_t>(i)].type != ecs::CPath::Cmd::Close) {
			++anchor;
		}
	}
	return anchor;
}

void ensureDepthSlot(ecs::CPaths& bag, size_t pathIndex) {
	if (bag.pathZOffsets.size() <= pathIndex) {
		bag.pathZOffsets.resize(pathIndex + 1);
	}
}

} // namespace

bool setPathDepth(ecs::CPaths& bag, int pathIndex, float depthMm) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	const size_t pi = static_cast<size_t>(pathIndex);
	ensureDepthSlot(bag, pi);
	const size_t n = nonCloseAnchorCount(bag.paths[pi]);
	if (n == 0 || std::abs(depthMm) <= 1e-6f) {
		bag.pathZOffsets[pi].clear();
		return true;
	}
	bag.pathZOffsets[pi].assign(n, depthMm);
	return true;
}

bool setAnchorDepth(ecs::CPaths& bag, int pathIndex, int commandIndex, float depthMm) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	const auto& path = bag.paths[static_cast<size_t>(pathIndex)];
	if (!validCmd(path, commandIndex)) {
		return false;
	}
	if (path.commands[static_cast<size_t>(commandIndex)].type == ecs::CPath::Cmd::Close) {
		return false;
	}
	const size_t pi = static_cast<size_t>(pathIndex);
	ensureDepthSlot(bag, pi);
	auto& z = bag.pathZOffsets[pi];
	const size_t n = nonCloseAnchorCount(path);
	if (z.size() < n) {
		z.resize(n, 0.f);
	}
	const size_t anchor = commandToAnchor(path, commandIndex);
	if (anchor >= z.size()) {
		return false;
	}
	z[anchor] = depthMm;
	bool allZero = true;
	for (float v : z) {
		if (std::abs(v) > 1e-6f) {
			allZero = false;
			break;
		}
	}
	if (allZero) {
		z.clear();
	}
	return true;
}

float anchorDepth(const ecs::CPaths& bag, int pathIndex, int commandIndex) {
	if (!validPath(bag, pathIndex)) {
		return 0.f;
	}
	const auto& path = bag.paths[static_cast<size_t>(pathIndex)];
	if (!validCmd(path, commandIndex)) {
		return 0.f;
	}
	if (path.commands[static_cast<size_t>(commandIndex)].type == ecs::CPath::Cmd::Close) {
		return 0.f;
	}
	const size_t pi = static_cast<size_t>(pathIndex);
	if (pi >= bag.pathZOffsets.size() || bag.pathZOffsets[pi].empty()) {
		return 0.f;
	}
	const size_t anchor = commandToAnchor(path, commandIndex);
	const auto& z = bag.pathZOffsets[pi];
	return anchor < z.size() ? z[anchor] : 0.f;
}

bool setPathFillPaint(ecs::CPaths& bag, int pathIndex, int32_t paintIndex) {
	if (!ensurePathPaintSlots(bag, pathIndex)) {
		return false;
	}
	const size_t i = static_cast<size_t>(pathIndex);
	bag.pathFillPaint[i] = paintIndex;
	if (paintIndex != ecs::kPaintSolid) {
		bag.pathFilled[i] = 1;
	}
	return true;
}

bool setPathStrokePaint(ecs::CPaths& bag, int pathIndex, int32_t paintIndex) {
	if (!ensurePathPaintSlots(bag, pathIndex)) {
		return false;
	}
	const size_t i = static_cast<size_t>(pathIndex);
	bag.pathStrokePaint[i] = paintIndex;
	if (paintIndex != ecs::kPaintSolid) {
		bag.pathStroked[i] = 1;
	}
	return true;
}

int addLinearGradient(ecs::CPaintLibrary& lib, const std::string& name, const glm::vec4& a,
					  const glm::vec4& b, float angleDeg) {
	ecs::CGradient g;
	g.name = name.empty() ? "Linear" : name;
	g.kind = ecs::CGradient::Kind::Linear;
	g.angle = angleDeg;
	g.stops.push_back({0.f, a, 1.f});
	g.stops.push_back({1.f, b, 1.f});
	const int idx = static_cast<int>(lib.gradients.size());
	lib.gradients.push_back(std::move(g));
	return idx;
}

int addRadialGradient(ecs::CPaintLibrary& lib, const std::string& name, const glm::vec4& a,
					  const glm::vec4& b) {
	ecs::CGradient g;
	g.name = name.empty() ? "Radial" : name;
	g.kind = ecs::CGradient::Kind::Radial;
	g.center = {0.5f, 0.5f};
	g.outerRadius = 1.f;
	g.stops.push_back({0.f, a, 1.f});
	g.stops.push_back({1.f, b, 1.f});
	const int idx = static_cast<int>(lib.gradients.size());
	lib.gradients.push_back(std::move(g));
	return idx;
}

namespace {

bool isOpenSingleContour(const ecs::CPath& p) {
	using Cmd = ecs::CPath::Cmd;
	if (p.commands.size() < 2 || p.commands.front().type != Cmd::MoveTo) {
		return false;
	}
	for (size_t i = 1; i < p.commands.size(); ++i) {
		const Cmd t = p.commands[i].type;
		if (t == Cmd::MoveTo || t == Cmd::Close) {
			return false;
		}
	}
	return true;
}

ecs::CPath reverseOpenPath(const ecs::CPath& p) {
	using Cmd = ecs::CPath::Cmd;
	ecs::CPath out;
	if (p.commands.size() < 2) {
		return p;
	}
	out.commands.reserve(p.commands.size());
	out.commands.push_back({Cmd::MoveTo, p.commands.back().p, {}, {}});
	for (size_t i = p.commands.size() - 1; i >= 1; --i) {
		const glm::vec2 prev = p.commands[i - 1].p;
		const auto& cmd = p.commands[i];
		if (cmd.type == Cmd::LineTo) {
			out.commands.push_back({Cmd::LineTo, prev, {}, {}});
		} else if (cmd.type == Cmd::CubicTo) {
			out.commands.push_back({Cmd::CubicTo, prev, cmd.c2, cmd.c1});
		} else if (cmd.type == Cmd::QuadTo) {
			out.commands.push_back({Cmd::QuadTo, prev, cmd.c1, {}});
		} else if (cmd.type == Cmd::ArcTo) {
			auto rev = cmd;
			rev.p = prev;
			rev.sweep = !cmd.sweep;
			out.commands.push_back(rev);
		}
	}
	return out;
}

void appendOpenPath(ecs::CPath& dst, const ecs::CPath& src) {
	if (src.commands.size() < 2) {
		return;
	}
	dst.commands.insert(dst.commands.end(), src.commands.begin() + 1, src.commands.end());
}

void prependOpenPath(ecs::CPath& dst, const ecs::CPath& src) {
	if (src.commands.size() < 2) {
		return;
	}
	ecs::CPath merged = src;
	merged.commands.insert(merged.commands.end(), dst.commands.begin() + 1, dst.commands.end());
	dst = std::move(merged);
}

} // namespace

JoinPathsResult joinConnectedPaths(ecs::CPaths& bag, const std::vector<int>& pathIndices,
								   float tolMm) {
	JoinPathsResult res;
	const float tol = std::max(tolMm, 1e-6f);

	std::vector<int> scope;
	if (pathIndices.empty()) {
		scope.reserve(bag.paths.size());
		for (size_t i = 0; i < bag.paths.size(); ++i) {
			if (!bag.isTravel(i)) {
				scope.push_back(static_cast<int>(i));
			}
		}
	} else {
		scope.reserve(pathIndices.size());
		for (int idx : pathIndices) {
			if (validPath(bag, idx) && !bag.isTravel(static_cast<size_t>(idx))) {
				scope.push_back(idx);
			}
		}
		std::sort(scope.begin(), scope.end());
		scope.erase(std::unique(scope.begin(), scope.end()), scope.end());
	}
	if (scope.empty()) {
		return res;
	}

	struct OpenEntry {
		int bagIdx = -1;
		ecs::CPath path;
		bool used = false;
	};
	std::vector<OpenEntry> open;
	std::vector<int> surviving;
	surviving.reserve(scope.size());
	for (int idx : scope) {
		const auto& p = bag.paths[static_cast<size_t>(idx)];
		if (isOpenSingleContour(p)) {
			open.push_back({idx, p, false});
		} else {
			surviving.push_back(idx);
		}
	}

	std::vector<int> consumed;
	for (size_t i = 0; i < open.size(); ++i) {
		if (open[i].used) {
			continue;
		}
		open[i].used = true;
		ecs::CPath cur = std::move(open[i].path);
		const int headIdx = open[i].bagIdx;

		bool grew = true;
		while (grew) {
			grew = false;
			const glm::vec2 curStart = cur.commands.front().p;
			const glm::vec2 curEnd = cur.commands.back().p;

			int bestJ = -1;
			int bestMode = -1; // 0: end->start, 1: end->end, 2: start->end, 3: start->start
			float bestDist = tol + 1.f;

			for (size_t j = 0; j < open.size(); ++j) {
				if (open[j].used) {
					continue;
				}
				const glm::vec2 cStart = open[j].path.commands.front().p;
				const glm::vec2 cEnd = open[j].path.commands.back().p;
				const float d0 = glm::distance(curEnd, cStart);
				if (d0 <= tol && d0 < bestDist) {
					bestDist = d0;
					bestJ = static_cast<int>(j);
					bestMode = 0;
				}
				const float d1 = glm::distance(curEnd, cEnd);
				if (d1 <= tol && d1 < bestDist) {
					bestDist = d1;
					bestJ = static_cast<int>(j);
					bestMode = 1;
				}
				const float d2 = glm::distance(curStart, cEnd);
				if (d2 <= tol && d2 < bestDist) {
					bestDist = d2;
					bestJ = static_cast<int>(j);
					bestMode = 2;
				}
				const float d3 = glm::distance(curStart, cStart);
				if (d3 <= tol && d3 < bestDist) {
					bestDist = d3;
					bestJ = static_cast<int>(j);
					bestMode = 3;
				}
			}

			if (bestJ < 0) {
				break;
			}
			auto& cand = open[static_cast<size_t>(bestJ)];
			cand.used = true;
			if (bestMode == 0) {
				appendOpenPath(cur, cand.path);
			} else if (bestMode == 1) {
				appendOpenPath(cur, reverseOpenPath(cand.path));
			} else if (bestMode == 2) {
				prependOpenPath(cur, cand.path);
			} else {
				prependOpenPath(cur, reverseOpenPath(cand.path));
			}
			consumed.push_back(cand.bagIdx);
			++res.joinedCount;
			grew = true;
		}

		if (cur.commands.size() >= 3 &&
			glm::distance(cur.commands.front().p, cur.commands.back().p) <= tol) {
			cur.commands.back().p = cur.commands.front().p;
			cur.commands.push_back({ecs::CPath::Cmd::Close, {}, {}, {}});
			++res.closedCount;
		}
		bag.paths[static_cast<size_t>(headIdx)] = std::move(cur);
		surviving.push_back(headIdx);
	}

	std::sort(consumed.begin(), consumed.end(), std::greater<int>());
	for (int idx : consumed) {
		deletePath(bag, idx);
	}

	// Remap surviving indices after deletions.
	std::sort(consumed.begin(), consumed.end());
	res.survivingIndices.reserve(surviving.size());
	for (int idx : surviving) {
		const int droppedBefore = static_cast<int>(
			std::lower_bound(consumed.begin(), consumed.end(), idx) - consumed.begin());
		res.survivingIndices.push_back(idx - droppedBefore);
	}
	std::sort(res.survivingIndices.begin(), res.survivingIndices.end());
	return res;
}

} // namespace pathEdit
} // namespace rigkit
