/*
BodySlide and Outfit Studio
See the included LICENSE file
*/
#pragma once

#include "components/ShrinkwrapSession.h"
#include "components/UndoState.h"
#include "project/EditorState.h"
#include "project/OutfitProject.h"
#include "render/GLSurface.h"
#include <algorithm>
#include <cmath>
#include <tuple>

namespace AdaptiveShrinkwrap {
enum class PreviewChange { AddRegion, RemoveRegion, Slice, Projection };

// Only structural edits change the selected comparison. Moving the cage,
// tuning parameters and refreshing the display leave it alone.
inline Preview NextPreview(Preview current, PreviewChange change, bool attached, Direction direction) {
	switch (change) {
		case PreviewChange::AddRegion: return current == Preview::Cage ? Preview::Attached : current;
		case PreviewChange::RemoveRegion: return !attached && current == Preview::Attached ? Preview::Cage : current;
		case PreviewChange::Slice: return Preview::Sections;
		case PreviewChange::Projection:
			if (direction != Direction::None)
				return Preview::Sections;
			if (current == Preview::Sections)
				return attached ? Preview::Attached : Preview::Cage;
			return current;
	}
	return current;
}

// Capture the same nonzero scale used by the transform brush. ApplyShapeEdits
// converts mesh-space point pairs to rest-space deltas once, on first Apply.
inline bool SliderTarget(OutfitProject& project, const EditorState& editor, nifly::NiShape* shape, UndoStateProject& state) {
	size_t index;
	if (!editor.bEditSlider || !shape || project.IsBaseShape(shape) || editor.activeSlider.empty() || !project.SliderIndexFromName(editor.activeSlider, index)
		|| !project.SliderShow(index) || project.SliderZap(index) || project.SliderUV(index) || project.SliderClamp(index) || project.SliderToggle(index))
		return false;
	float value = project.SliderValue(index);
	if (!std::isfinite(value) || std::abs(value) < 1e-6f)
		return false;
	state.sliderName = editor.activeSlider;
	state.sliderscale = value;
	return true;
}

// Keep the existing orbit and center on the visible target. The default bounding
// sphere wastes most of a wide viewport on narrow or nearly planar garments.
inline void FrameTarget(GLSurface& view, const Points& points, int width, int height) {
	if (points.empty() || width <= 0 || height <= 0)
		return;
	view.FrameModelPoints(points);
	view.camPos.Zero();
	glm::mat4 projection, modelView;
	const float aspect = float(width) / height;
	// At zero distance the orthographic matrix would be singular. Use unit
	// height when measuring the projected extents, then fit the actual view.
	if (!view.perspective)
		view.camPos.z = -1;
	view.ComputeCameraMatrices(aspect, projection, modelView);
	float distance = .0001f;
	for (const auto& p : points) {
		auto eye = modelView * glm::vec4(p.x, p.y, p.z, 1);
		float extent = std::max(std::abs(eye.x * projection[0][0]), std::abs(eye.y * projection[1][1]));
		if (view.perspective)
			distance = std::max(distance, eye.z + 1.1f * extent);
		else
			distance = std::max({distance, 1.1f * extent, eye.z + 1, -eye.z - 1});
	}
	// Leave room in front of the closest point even on an end-on strip.
	view.camPos.z = -distance * 1.02f;
	if (!view.perspective) {
		// Match the offset of GLSurface's orthographic projection window.
		view.camPos.x = view.camOffset.z * aspect * .5f;
		view.camPos.y = view.camOffset.z * .5f;
	}
	// GetPickRay unprojects the far plane. Keep it representable even on
	// tiny ornaments where a fixed far clip rounds to infinity.
	float nearClip = std::min(.1f, distance * .001f);
	view.SetDepthClip(nearClip, std::max(distance * 4, std::min(1000.f, nearClip * 100000)));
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

// Coordinates are in viewport pixels. A box includes all visible cage layers,
// including controls at the same screen position on the far side of the cage.
struct ScreenControl {
	size_t index;
	float x, y, depth;
};

inline int PickControl(const std::vector<ScreenControl>& points, int x, int y, int radius, int after = -1) {
	using Hit = std::tuple<float, float, int>;
	std::optional<Hit> first, current, next;
	auto hit = [&](const ScreenControl& p) {
		float dx = p.x - x, dy = p.y - y;
		return Hit{dx * dx + dy * dy, p.depth, int(p.index)};
	};
	if (after >= 0)
		for (const auto& p : points)
			if (int(p.index) == after)
				current = hit(p);
	for (const auto& p : points) {
		auto candidate = hit(p);
		if (std::get<0>(candidate) > radius * radius)
			continue;
		if (!first || candidate < *first)
			first = candidate;
		if (current && candidate > *current && (!next || candidate < *next))
			next = candidate;
	}
	return next ? std::get<2>(*next) : first ? std::get<2>(*first) : -1;
}

enum class Selection { Replace, Add, Subtract, Invert };

inline std::vector<size_t> SelectControls(const std::vector<size_t>& selected, const std::vector<size_t>& hits, Selection mode, size_t count) {
	// Preserve order so the most recently added point still defines Select Layer.
	if (mode == Selection::Replace)
		return hits;
	std::vector<bool> inBox(count), wasSelected(count);
	for (auto i : hits)
		inBox[i] = true;
	std::vector<size_t> result;
	for (auto i : selected) {
		wasSelected[i] = true;
		if (!inBox[i] || mode == Selection::Add)
			result.push_back(i);
	}
	if (mode != Selection::Subtract)
		for (auto i : hits)
			if (!wasSelected[i])
				result.push_back(i);
	return result;
}

inline std::vector<size_t> BoxHits(const std::vector<ScreenControl>& points, int x0, int y0, int x1, int y1) {
	std::vector<size_t> hits;
	for (const auto& p : points)
		if (p.x >= std::min(x0, x1) && p.x <= std::max(x0, x1) && p.y >= std::min(y0, y1) && p.y <= std::max(y0, y1))
			hits.push_back(p.index);
	return hits;
}

// Grow/shrink one face-adjacent ring in the undeformed grid. A missing
// neighbor at a boundary is not an unselected control.
inline void SelectRing(std::vector<size_t>& selected, const Lattice& cage, const Grid& grid, bool grow) {
	std::vector<bool> active(cage.Controls().size());
	for (auto i : selected)
		active[i] = true;
	auto next = active;
	for (int w = 0; w < grid.count[2]; ++w)
		for (int v = 0; v < grid.count[1]; ++v)
			for (int u = 0; u < grid.count[0]; ++u) {
				auto i = cage.Index(u, v, w);
				if (active[i] == grow)
					continue;
				for (int d : {-1, 1})
					for (auto j : {cage.Index(u + d, v, w), cage.Index(u, v + d, w), cage.Index(u, v, w + d)})
						if (j < active.size() && active[j] == grow)
							next[i] = grow;
			}
	selected.clear();
	for (size_t i = 0; i < next.size(); ++i)
		if (next[i])
			selected.push_back(i);
}

inline void SelectControl(std::vector<size_t>& selected, int hit, bool shift, bool ctrl) {
	if (!shift && !ctrl)
		selected.clear();
	if (hit < 0)
		return;
	auto it = std::find(selected.begin(), selected.end(), size_t(hit));
	if (it == selected.end())
		selected.push_back(hit);
	else
		selected.erase(it);
}

// Local drag history must never push project edits before Apply.
class CageHistory {
	std::vector<Points> undo, redo;

public:
	void Record(const Points& before, const Points& after) {
		if (before == after)
			return;
		if (undo.size() == 40)
			undo.erase(undo.begin());
		undo.push_back(before);
		redo.clear();
	}

	bool Step(Lattice& cage, bool forward) {
		auto& from = forward ? redo : undo;
		auto& to = forward ? undo : redo;
		if (from.empty())
			return false;
		auto current = cage.Controls();
		if (!cage.SetControls(from.back()))
			return false;
		to.push_back(std::move(current));
		from.pop_back();
		return true;
	}
};

inline bool UsesVector(Direction direction) {
	return direction == Direction::Model || direction == Direction::Lattice;
}
} // namespace AdaptiveShrinkwrap
