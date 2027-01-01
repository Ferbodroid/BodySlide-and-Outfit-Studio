/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#pragma once

#include "Object3d.hpp"
#include "MeshAnalysis.h"

#include <functional>
#include <memory>
#include <vector>

// Changes meshes as a whole on plain vertex and triangle data in one coordinate space: turning flipped triangles back
// and making body morphs where an outfit presses in. Doesn't depend on the editor.
namespace MeshDeform {

struct UntangleOptions {
	int maxRings = 4;		   // How many rings of neighbors around the flipped triangles the fix may change
	int iterations = 40;	   // Smoothing passes per ring
	float strength = 0.5f;	   // Of each pass, 0 to 1
	float weldDistance = 1e-4f; // Copies of a vertex along split seams closer than this move together
};

struct UntangleResult {
	size_t flippedBefore = 0;
	size_t flippedAfter = 0;
	size_t movedVertices = 0;
	float maxMove = 0.0f;
	int rings = 0; // Rings of neighbors the fix needed
};

// Turns triangles that flipped between two vertex positions back: the change from before to after is smoothed
// around them, ring by ring, until they face the way they did before. The rest of the change stays, so the mesh
// keeps its relief. after is changed in place. freedom (optional, 0 to 1 per vertex) keeps masked vertices where
// they are. Nothing changes when the fix would leave more flipped triangles than there were.
UntangleResult UntangleFlips(const std::vector<nifly::Vector3>& before,
							 std::vector<nifly::Vector3>& after,
							 const std::vector<nifly::Triangle>& tris,
							 const std::vector<float>* freedom,
							 const UntangleOptions& options);

struct ContactMorphOptions {
	float contactDistance = 0.45f; // Body vertices this close to the cover are under it
	float tentDistance = 2.0f;	   // And those with the cover in front of them this close, where it tents over the body
	float depth = 1.3f;			   // How far the covered body sinks in
	float depthWidth = 1.8f;	   // How far in from the edge of the covered area the full depth is reached
	float bulge = 0.85f;		   // How far the body swells out past the edge, where the body next to it sank the full depth
	float bulgeWidth = 1.2f;	   // Distance from the edge to the top of the swell, which fades out after it
	int smoothing = 5;			   // Passes that smooth the result
	float weldDistance = 1e-4f;	   // Copies of a vertex along split seams closer than this move together
	bool compensatePatch = false; // Lift the patch and its followers together
	float extraLift = 0.0f;        // Signed adjustment to the measured lift, in NIF units
	bool affectBody = false;      // Include the reference in the skin patch slider
	float bodyGap = 0.05f;        // Inward distance from the patch at full strength
	float upperBulge = 1.0f;     // Multipliers for outward motion above and below the garment
	float lowerBulge = 1.0f;
	float patchCutoff = 0.0f;     // Minimum pre-lift movement in NIF units to seed a patch (zero keeps the full footprint)
};

struct ContactMorph {
	// Per body vertex, along the outward vertex normal: negative sinks in, positive swells out
	std::vector<float> offsets;
	std::vector<nifly::Vector3> deltas;
	// Per body vertex, the distance along the surface to the edge of the covered area: positive under the cover
	std::vector<float> edgeDistance;
	size_t covered = 0;
	float maxDepth = 0.0f;
	float maxBulge = 0.0f;
};

// For exposed skin, carry the contact at the nearest edge along the surface.
// The sample index distinguishes direct contact from a neighboring bulge.
struct ContactOrigin {
    int face = -1;
    int sample = -1;
};

// Optional per-surface inputs and outputs for the two skin patch passes.
struct ContactSampling {
    const MeshAnalysis::WeldGroups* welds = nullptr;
    std::vector<bool>* midpointSeeds = nullptr;
    std::vector<ContactOrigin>* origins = nullptr;
    std::function<bool(const nifly::Vector3&)> inside;
    const std::vector<bool>* thinFaces = nullptr; // Per triangle of the combined pressure surface
};

// A body morph for an outfit that presses into it, e.g. a tight top squishing the breasts: the body under the cover
// sinks in, smoothly from the edge of the covered area, and swells out just past it. Distances are measured along the
// body's surface, so the shape follows the cover's outline without the creases of a box mask. freedom (optional, 0 to 1
// per body vertex) keeps masked vertices where they are.
ContactMorph MakeContactMorph(const std::vector<nifly::Vector3>& bodyVerts,
							  const std::vector<nifly::Triangle>& bodyTris,
							  const std::vector<nifly::Vector3>& coverVerts,
							  const std::vector<nifly::Triangle>& coverTris,
							  const std::vector<float>* freedom,
							  const ContactMorphOptions& options, float normalSign = 0,
							  const ContactSampling& sampling = {});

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

// Share the original and displaced distance queries across all followers.
// The original vertices and triangles must outlive these queries.
class Clearance {
    struct Data;
    std::unique_ptr<Data> data;
    float radius;
public:
    Clearance(const std::vector<nifly::Vector3>& body, const std::vector<nifly::Triangle>& tris,
              const std::vector<nifly::Vector3>& deltas, float radius, float normalSign = 0);
    ~Clearance();
    void FitCuff(const std::vector<nifly::Vector3>& points, const std::vector<nifly::Triangle>& tris,
                 std::vector<nifly::Vector3>& deltas) const;
    void Restore(const std::vector<nifly::Vector3>& points, std::vector<nifly::Vector3>& deltas, bool penetrationOnly) const;
};

// Deltas for vertices that sit on or near a body, following the body's morph: each moves like the closest point of
// the body's surface, fully up to three quarters of the radius from it and fading out to nothing at the radius. With
// pointTris the motion is smoothed over the points' mesh so pieces move as a whole, and points that would end up
// closer to the body than they were go back out to their old gap.
std::vector<nifly::Vector3> FollowDeltas(const std::vector<nifly::Vector3>& bodyVerts,
										 const std::vector<nifly::Triangle>& bodyTris,
										 const std::vector<nifly::Vector3>& bodyDeltas,
										 const std::vector<nifly::Vector3>& points,
										 const std::vector<nifly::Triangle>& pointTris,
										 float radius);

} // namespace MeshDeform
