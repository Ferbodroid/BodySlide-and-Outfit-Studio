/*
BodySlide and Outfit Studio
See the included LICENSE file
*/
#pragma once

#include "components/ShrinkwrapSession.h"
#include "render/GLSurface.h"
#include <algorithm>
#include <cmath>

namespace AdaptiveShrinkwrap {
// Keep the existing orbit and center on the visible target. The default bounding
// sphere wastes most of a wide viewport on narrow or nearly planar garments.
inline void FrameTarget(GLSurface& view, const Points& points, int width, int height) {
	if (points.empty() || width <= 0 || height <= 0)
		return;
	view.FrameModelPoints(points);
	view.camPos.Zero();
	glm::mat4 projection, modelView;
	view.ComputeCameraMatrices(float(width) / height, projection, modelView);
	float distance = .0001f;
	for (const auto& p : points) {
		auto eye = modelView * glm::vec4(p.x, p.y, p.z, 1);
		float extent = std::max(std::abs(eye.x * projection[0][0]), std::abs(eye.y * projection[1][1]));
		distance = std::max(distance, eye.z + 1.1f * extent);
	}
	// Leave room in front of the closest point even on an end-on strip.
	view.camPos.z = -distance * 1.02f;
	view.SetDepthClip(std::min(.1f, distance * .001f), std::max(1000.f, distance * 4));
	view.UpdateProjection();
}

inline void ZoomTarget(GLSurface& view, int rotation, bool fine) {
	if (!rotation)
		return;
	float start = view.camPos.z;
	view.DollyCamera(rotation);
	// Bound a wheel step relative to the orbit distance, even below one
	// integer dolly unit. Shift uses one tenth of the normal step.
	float limit = std::abs(start) * .12f;
	float step = std::clamp(view.camPos.z - start, -limit, limit);
	view.camPos.z = std::min(-2 * view.zNear, start + step * (fine ? .1f : 1.f));
}

inline void SelectControl(std::vector<size_t>& selected, int hit, bool shift, bool ctrl) {
	if (!shift && !ctrl)
		selected.clear();
	if (hit < 0)
		return;
	auto it = std::find(selected.begin(), selected.end(), size_t(hit));
	if (it == selected.end())
		selected.push_back(hit);
	else if (ctrl)
		selected.erase(it);
}

inline bool UsesVector(Direction direction) {
	return direction == Direction::Model || direction == Direction::Lattice;
}
} // namespace AdaptiveShrinkwrap
