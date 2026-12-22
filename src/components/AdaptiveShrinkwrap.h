/*
BodySlide and Outfit Studio
See the included LICENSE file
*/
#pragma once

#include "MeshAnalysis.h"
#include <array>

namespace AdaptiveShrinkwrap {
using nifly::Matrix3;
using nifly::Vector3;
using Points = std::vector<Vector3>;
using Faces = std::vector<nifly::Triangle>;

// Convert each mesh with its own MatTransform::ApplyTransform before binding.
// A key identifies one shape and topology generation, independent of projection.
struct Surface {
	uint64_t key = 0;
	Points vertices;
	Faces faces;
};
enum class Error { None, MissingSurface, Topology, Facet, Barycentric, Degenerate, Nonfinite, Weight, Count, Unbound, Configuration };
struct Status {
	Error error = Error::None;
	size_t index = 0;
	explicit operator bool() const { return error == Error::None; }
};
enum class Mode { Follow, Snap };
struct Binding {
	size_t facet;
	Vector3 bary;
	Matrix3 restFrame;
	Vector3 offset;
};

class Attachments {
	Surface original{};
	Points samples;
	std::vector<Binding> bindings;

public:
	// One ordered sample per target. For directional hits pass facet and bary from NearestRayHit.
	Status Bind(const Surface& surface, const Points& target, const std::vector<MeshAnalysis::SurfacePoint>& hits);
	Status BindClosest(const Surface& surface, const Points& target, float radius);
	Status Follow(const Surface& current, Points& result, Mode mode = Mode::Follow) const;
	// Fit samples once, then apply the common transform to any rest region.
	Status Rigid(const Surface& current, MeshAnalysis::SimilarityTransform& transform) const;
	const Points& Rest() const { return samples; }
};

struct Grid {
	std::array<int, 3> count{2, 2, 2};
	Vector3 center;
	Matrix3 rotation;
	Vector3 dimensions{2, 2, 2};
	float falloff = 1;
};
struct Diagnostics {
	size_t collapsed = 0, inverted = 0, extreme = 0, nonfinite = 0;
};
class Lattice {
	struct Sample {
		size_t first;
		std::array<float, 8> weights;
	};
	Grid grid;
	Points target, original, controls;
	std::array<size_t, 8> corners{};
	std::vector<Sample> cache;

public:
	// Explicit reconstruction replaces placement, target, cache and all edits together.
	Status ResetGrid(const Grid& placement, const Points& rest);
	void ResetEdits() { controls = original; }
	const Points& Original() const { return original; }
	const Points& Controls() const { return controls; }
	const Points& Rest() const { return target; }
	// U varies fastest. Controls, pivot and edits use lattice-local length units.
	size_t Index(int u, int v, int w) const { return u + grid.count[0] * (v + grid.count[1] * w); }
	Status Edit(const std::vector<size_t>& selected, const Vector3& translation, const Matrix3& linear = {}, const Vector3& pivot = {});
	Status SetControls(const Points& positions);
	Status Evaluate(Points& result, float strength = 1) const;
	Diagnostics Inspect() const;
};

// Evaluate the cage first. Pass Follow output or rigidly transformed rest points as goals.
// Only consume output after success. Weights of zero ignore the corresponding goal.
Status Blend(Points& guide, const Points& goals, const std::vector<float>& weights);
} // namespace AdaptiveShrinkwrap
