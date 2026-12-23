/*
BodySlide and Outfit Studio
See the included LICENSE file
*/
#pragma once
#include "SectionPath.h"

class Mesh;
struct UndoStateShape;

namespace AdaptiveShrinkwrap {
Surface ReadMesh(const Mesh& mesh, uint64_t key);
Surface ReadReference(const Mesh& mesh, uint64_t key);

enum class Preview { Cage, Attached, Sections };

struct Region {
	std::vector<size_t> indices;
	Attachments binding;
	float weight = 1;
	Mode mode = Mode::Follow;
	bool rigid = false;
};

// A single target in viewport model space. Reference keys are valid for one dialog.
class Session {
	SectionPath path;
	Points normals, guide, goals, samples;
	std::vector<float> weights;
	Points result;

public:
	Grid grid;
	Lattice cage;
	std::vector<Region> regions;
	std::vector<Section> sections;
	PathReport report;

	Status Place(const Grid& placement, const Points& rest);
	Status Bind(Region& region, const Surface& reference, float distance);
	// Slice an open, approximately straight band along one cage axis.
	Status Slice(const Faces& faces, int length, int depth, int sign, int count);
	Status Evaluate(Preview preview, float strength, const Surface& reference, const ProjectionSurface* body, PathOptions options);
	const Points& Result() const { return result; }
	bool Changes(const Mesh& mesh, const Faces& faces, UndoStateShape& change) const;

private:
	// Transform the displacement only, preserving untouched local coordinates exactly.
	Vector3 Local(size_t i, Vector3 original, const nifly::MatTransform& inverse) const { return original + inverse.ApplyTransformToDiff(result[i] - cage.Rest()[i]); }
};
} // namespace AdaptiveShrinkwrap
