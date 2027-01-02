/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#pragma once

#include "MeshDeform.h"

namespace MeshDeform {

// Optional subdivided evaluation surface. Locate anatomical landmarks on
// the full reference first. Each sample belongs to one original edge (or vertex).
struct ContactSurface {
    const std::vector<nifly::Vector3>& points;
    const std::vector<nifly::Triangle>& triangles;
    const std::vector<nifly::Edge>& parents;
    float normalSign = 0;
};

// Use breast skin weights and the rest mesh to locate each side. Contact and
// redistribution use the active shape. Empty if neither side has usable contact.
std::vector<nifly::Vector3> BreastDeltas(const std::vector<nifly::Vector3>& restBody,
                                         const std::vector<nifly::Vector3>& body,
                                         const std::vector<nifly::Triangle>& triangles,
                                         const MeshAnalysis::BoneWeightMap& weights,
                                         const std::vector<nifly::Vector3>& cover,
                                         const std::vector<nifly::Triangle>& coverTris,
                                         const ContactMorphOptions& options,
                                         const ContactSurface* patch = nullptr,
                                         const nifly::Vector3& up = {0, 0, 1},
                                         const ContactSampling& sampling = {});

// Find the upper rim of a sleeve or stocking on the rest mesh. Evaluate its displacement
// on the active shape, returning an empty vector when no complete, close-fitting rim is found.
std::vector<nifly::Vector3> CuffDeltas(const std::vector<nifly::Vector3>& restBody,
                                       const std::vector<nifly::Vector3>& body,
                                       const std::vector<nifly::Triangle>& triangles,
                                       const MeshAnalysis::BoneWeightMap& weights,
                                       const std::vector<nifly::Vector3>& restCover,
                                       const std::vector<nifly::Vector3>& cover,
                                       const ContactMorphOptions& options,
                                       std::vector<bool>* limb = nullptr,
                                       const ContactSurface* patch = nullptr,
                                       bool thinStrap = false);

struct BulgeSample {
	nifly::Vector3 normal;
	float scale = 1.0f;
};

// Sample the same displacement field on the body and the outfit. Averaging vectors over a physical radius
// lets small details move together even where their normals differ or the mesh is very dense.
// The surface must outlive the sampler.
class ContactSampler {
    struct Data;
    std::unique_ptr<Data> data;
public:
    ContactSampler(const std::vector<nifly::Vector3>& body, const std::vector<nifly::Triangle>& tris, float radius);
    ~ContactSampler();
    // Optional normals are filtered in place using the same neighborhood.
    std::vector<nifly::Vector3> Sample(const std::vector<nifly::Vector3>& deltas,
                                      const std::vector<nifly::Vector3>& points,
                                      const std::vector<BulgeSample>& bulge = {},
                                      std::vector<nifly::Vector3>* smoothNormals = nullptr) const;
};

// Extend the measured depth over the adjacent bulge so lifting the patch preserves its relief.
std::vector<nifly::Vector3> PatchLift(const std::vector<nifly::Vector3>& body,
                                     const std::vector<nifly::Triangle>& triangles,
                                     std::vector<nifly::Vector3> normals,
                                     const std::vector<nifly::Vector3>& deltas,
                                     const std::vector<float>& support,
                                     float width, float fade, float clearance, const MeshAnalysis::WeldGroups& welds);

} // namespace MeshDeform
