/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#pragma once

#include "ProjectOperations.h"

namespace SqueezeGeometry {

// Sink the idle patch just below the reference to avoid depth fighting.
inline constexpr float SqueezePatchInset = 0.01f;

inline nifly::Edge PatchEdge(uint16_t a, uint16_t b) {
    return a < b ? nifly::Edge(a, b) : nifly::Edge(b, a);
}

std::vector<nifly::Vector3> PatchNormals(const std::vector<nifly::Vector3>& verts, const std::vector<nifly::Triangle>& tris, float normalSign = 0,
                                         const MeshAnalysis::WeldGroups* welds = nullptr);

bool CropSqueezePatch(SqueezePatch& patch, const std::vector<nifly::Vector3>& body, const std::vector<nifly::Triangle>& tris,
                      const std::vector<nifly::Vector3>& source, const std::vector<bool>& limb,
                      const std::vector<float>& influence, const std::vector<float>& mask,
                      float radius, const MeshAnalysis::WeldGroups& welds, size_t triangleLimit);

std::vector<size_t> TrimSqueezePatch(SqueezePatch& patch, const std::vector<nifly::Triangle>& tris,
                                     const std::vector<nifly::Vector3>& motion, const std::vector<float>& freedom,
                                     const MeshAnalysis::WeldGroups& welds, float cutoff, bool compensate);

void EaseSqueezeRim(const std::vector<nifly::Vector3>& points, const std::vector<nifly::Triangle>& faces,
                    const MeshAnalysis::WeldGroups& welds, const std::vector<bool>& border,
                    const std::vector<nifly::Vector3>& motion, float gap, bool taperLift, std::vector<float>& freedom);

OpResult RecessSqueezeBody(SqueezePatch& patch, const std::vector<nifly::Vector3>& body, const std::vector<nifly::Triangle>& tris,
                           const std::vector<float>& response, const std::vector<nifly::Vector3>& normals,
                           const MeshDeform::ContactMorphOptions& options, SqueezeArea area,
                           const MeshAnalysis::WeldGroups& welds, const std::vector<float>& freedom);

} // namespace SqueezeGeometry
