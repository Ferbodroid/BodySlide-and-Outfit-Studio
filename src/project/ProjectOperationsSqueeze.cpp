/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#include "ProjectOperations.h"
#include "SqueezePatch.h"
#include "NifUtil.hpp"
#include "components/ClippingFixer.h"
#include "components/MaskOps.h"
#include "components/MaskTransfer.h"
#include "components/Squeeze.h"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <map>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <utility>

using namespace nifly;
using namespace SqueezeGeometry;

namespace {
// The cage limits the reach of contact, including the free skin beside a band.
// Where it cuts several surfaces, let each connected accessory pick the surface
// closest to most of its vertices. Two bracelets in one shape can pick different arms.
std::vector<float> SqueezeInfluence(const SqueezeLattice& cage,
                                    const std::vector<Vector3>& body, const std::vector<Triangle>& bodyTris,
                                    const std::vector<Vector3>& cover, const std::vector<Triangle>& coverTris,
                                    const MeshDeform::ContactMorphOptions& options, std::vector<bool>* seeds, bool subdivided) {
    std::vector<float> weights(body.size());
    std::vector<bool> inside(body.size());
    for (size_t i = 0; i < body.size(); i++) {
        weights[i] = cage.Influence(body[i]);
        // Midpoint contact is already clipped to the cage. Include its
        // parents for limb selection without extending the actual falloff.
        inside[i] = weights[i] > 0 || (seeds && i < seeds->size() && (*seeds)[i]);
    }
    // ConnectedParts requires whole faces. A narrow cage can contain a
    // single row of new edges, so complete those faces for connectivity only.
    if (subdivided) {
        for (const auto& t : bodyTris)
            if ((weights[t.p1] > 0) + (weights[t.p2] > 0) + (weights[t.p3] > 0) == 2)
                inside[t.p1] = inside[t.p2] = inside[t.p3] = true;
    }
    int count = 0;
    const auto parts = MeshAnalysis::ConnectedParts(body, bodyTris, options.weldDistance, &inside, &count);
    if (count <= 1)
        return weights;

    int pieces = 0;
    const auto accessory = MeshAnalysis::ConnectedParts(cover, coverTris, options.weldDistance, nullptr, &pieces);
    const auto hits = MeshAnalysis::ClosestSurfacePoints(body, bodyTris, cover, std::max(options.contactDistance, options.tentDistance));
    // A single connected outfit can span both legs. Vote independently on each side.
    std::vector<std::map<int, int>> votes(cage.mirrorX ? 2 * pieces : pieces);
    for (size_t i = 0; i < hits.size(); i++) {
        if (hits[i].triangle < 0 || cage.Influence(cover[i]) <= 0)
            continue;
        const bool opposite = cage.mirrorX && cage.normal.dot(cover[i]) < cage.plane;
        auto& piece = votes[accessory[i] + (opposite ? pieces : 0)];
        const auto& t = bodyTris[hits[i].triangle];
        for (auto v : {t.p1, t.p2, t.p3})
            if (parts[v] >= 0)
                ++piece[parts[v]];
    }
    std::vector<bool> keep(count);
    for (const auto& piece : votes) {
        if (!piece.empty()) {
            auto best = std::max_element(piece.begin(), piece.end(), [](const auto& a, const auto& b) { return a.second < b.second; });
            keep[best->first] = true;
        }
    }
    for (size_t i = 0; i < body.size(); i++)
        if (parts[i] < 0 || !keep[parts[i]]) {
            weights[i] = 0;
            if (seeds && !seeds->empty())
                (*seeds)[i] = false;
        }
    return weights;
}

// Classify outward samples by the nearby fabric, so tilted bands and separate
// accessories need no common center. A cuff has just one exposed rim.
std::vector<MeshDeform::BulgeSample> SqueezeBulges(const std::vector<Vector3>& body, const std::vector<Vector3>& normals,
                                                   const std::vector<Vector3>& source, const std::vector<Vector3>& cover,
                                                   const std::vector<Triangle>& tris, const Vector3& up,
                                                   const MeshDeform::ContactMorphOptions& options) {
    std::vector<MeshDeform::BulgeSample> bulge(body.size());
    std::vector<Vector3> points;
    std::vector<size_t> indices;
    for (size_t i = 0; i < body.size(); ++i) {
        bulge[i].normal = normals[i];
        if (source[i].dot(normals[i]) <= 0)
            continue;
        if (tris.empty() || options.upperBulge == options.lowerBulge)
            bulge[i].scale = options.upperBulge;
        else {
            points.push_back(body[i]);
            indices.push_back(i);
        }
    }
    const auto hits = MeshAnalysis::ClosestSurfacePoints(cover, tris, points, std::sqrt(FLT_MAX));
    for (size_t j = 0; j < hits.size(); ++j) {
        const auto& h = hits[j];
        if (h.triangle < 0)
            continue;
        const auto& t = tris[h.triangle];
        const auto rim = cover[t.p1] * h.u + cover[t.p2] * h.v + cover[t.p3] * h.w;
        // Blend at a vertical edge where neither side is clearly above the other.
        const float height = up.dot(points[j] - rim);
        const float upper = std::clamp(.5f + 2 * height / std::max(h.distance, 1e-4f), 0.f, 1.f);
        bulge[indices[j]].scale = upper * options.upperBulge + (1 - upper) * options.lowerBulge;
    }
    return bulge;
}

struct SqueezeSource {
    MatTransform transform;
    std::vector<Vector3> local, vertices;
    std::vector<Triangle> triangles;
    std::vector<float> weights;
};

struct SqueezeFace {
    size_t shape, triangle;
};

// A bulge inherits its pressing edge's weight, even beyond contact distance.
// Sample the intact pressing islands so a lock within a strap survives
// smoothing. A separate masked decoration must not mask the skin below it.
std::vector<float> SqueezeFreedom(const std::vector<SqueezeSource>& sources, const std::vector<Vector3>& points,
                                  const std::vector<SqueezeFace>& faces, const std::vector<MeshDeform::ContactOrigin>& origins,
                                  float reach, float weldDistance) {
    std::vector<float> freedom(points.size(), 1.f), transferred;
    std::vector<bool> matched;
    for (size_t j = 0; j < sources.size(); ++j) {
        const auto& source = sources[j];
        if (source.weights.empty())
            continue;
        // With whole pieces masked, contact filtering already did all the work.
        const auto& weights = source.weights;
        if (std::all_of(source.triangles.begin(), source.triangles.end(), [&](const Triangle& t) {
                const float w = weights[t.p1];
                return (w == 0 || w == 1) && weights[t.p2] == w && weights[t.p3] == w;
            }))
            continue;
        int count = 0;
        const auto parts = MeshAnalysis::ConnectedParts(source.vertices, source.triangles, weldDistance, nullptr, &count);
        std::vector<bool> pressing(count);
        for (const auto& face : faces)
            if (face.shape == j)
                pressing[parts[source.triangles[face.triangle].p1]] = true;
        std::vector<Triangle> surface;
        for (const auto& t : source.triangles)
            if (pressing[parts[t.p1]])
                surface.push_back(t);
        if (surface.empty())
            continue;
        MaskTransfer::CopyMask(source.vertices, surface, source.weights, points, reach, transferred, matched);
        for (size_t i = 0; i < origins.size(); ++i) {
            const auto& origin = origins[i];
            if (origin.face < 0 || faces[origin.face].shape != j)
                continue;
            if (matched[i] && !transferred[i])
                freedom[i] = 0;
            else if (matched[origin.sample])
                freedom[i] = transferred[origin.sample];
        }
    }
    return freedom;
}

// Filter the pressure source before fitting a lattice, finding a cuff or
// testing contact. Keep the follower mesh and its indices intact.
bool SqueezeSurface(const SqueezeSource& source, std::vector<Vector3>& points, std::vector<Triangle>& faces,
                    std::vector<Vector3>& rest, SqueezeArea area, const MeshDeform::ContactMorphOptions& options,
                    std::vector<bool>& selected, size_t shape, std::vector<SqueezeFace>& originals) {
    const auto& verts = source.vertices;
    const auto& tris = source.triangles;
    const auto& weights = source.weights;
    // A mask boundary must not create an artificial open edge.
    std::vector<bool> rim;
    if (area == SqueezeArea::OpenEdges)
        rim = MeshAnalysis::NearOpenEdges(verts, tris, 2 * options.depthWidth, options.weldDistance);

    std::vector<Vector3> restPoints;
    std::vector<int> indices(verts.size(), -1);
    std::unordered_map<Edge, uint16_t> midpoints;
    auto vertex = [&](uint16_t v) {
        if (indices[v] < 0) {
            indices[v] = static_cast<int>(points.size());
            points.push_back(verts[v]);
            if (!rest.empty())
                restPoints.push_back(rest[v]);
        }
        return static_cast<uint16_t>(indices[v]);
    };
    auto midpoint = [&](uint16_t a, uint16_t b) {
        auto [it, added] = midpoints.emplace(PatchEdge(a, b), static_cast<uint16_t>(points.size()));
        if (added)
            points.push_back((verts[a] + verts[b]) * .5f);
        return it->second;
    };
    auto unmasked = [&](uint16_t v) { return weights.empty() || weights[v] > 0; };
    selected.resize(tris.size());
    for (size_t i = 0; i < tris.size(); ++i) {
        const auto& t = tris[i];
        if (std::max({t.p1, t.p2, t.p3}) >= verts.size())
            return false;
        if (!rim.empty() && !rim[t.p1] && !rim[t.p2] && !rim[t.p3])
            continue;
        if (area == SqueezeArea::Cuffs) {
            // Find the true rim on the complete sleeve. Removing a masked
            // arc would break the ring or make the cut look like a new hem.
            selected[i] = unmasked(t.p1) || unmasked(t.p2) || unmasked(t.p3);
            for (auto v : {t.p1, t.p2, t.p3})
                vertex(v);
            continue;
        }
        if (area != SqueezeArea::Unmasked && (!unmasked(t.p1) || !unmasked(t.p2) || !unmasked(t.p3)))
            continue;
        // Use complete free faces for automatic detection. Unmasked area
        // also supports a single free vertex by cutting mixed edges in
        // half, so the masked corners themselves never supply contact.
        uint16_t polygon[4];
        int count = 0;
        auto previous = t.p3;
        for (auto v : {t.p1, t.p2, t.p3}) {
            if (area == SqueezeArea::Unmasked && unmasked(previous) != unmasked(v))
                polygon[count++] = midpoint(previous, v);
            if (unmasked(v))
                polygon[count++] = vertex(v);
            previous = v;
        }
        if (points.size() > UINT16_MAX)
            return false;
        if (count < 3)
            continue;
        faces.emplace_back(polygon[0], polygon[1], polygon[2]);
        originals.push_back({shape, i});
        if (count == 4) {
            faces.emplace_back(polygon[0], polygon[2], polygon[3]);
            originals.push_back({shape, i});
        }
    }
    if (area == SqueezeArea::Cuffs && std::none_of(selected.begin(), selected.end(), [](bool used) { return used; }))
        points.clear();
    rest = std::move(restPoints);
    return true;
}

} // namespace

OpResult ProjectOperations::PrepareSqueeze(const std::vector<NiShape*>& covers,
                                           const std::vector<NiShape*>& followers,
                                           const MeshDeform::ContactMorphOptions& options,
                                           float radius,
                                           UndoStateProject& state,
                                           SqueezeArea area,
                                           SqueezePatch* skinPatch,
                                           SqueezeLattice* lattice,
                                           const std::vector<NiShape*>& thinStraps) {
    NiShape* body = project.GetBaseShape();
    state = {};
    if (lattice)
        lattice->grid.dimensions = {};
    if (skinPatch)
        *skinPatch = {};
    if (!body || covers.empty())
        return OpResult::Fail("Set a reference and select at least one shape that presses into it.");
    if (project.bPose)
        return OpResult::Fail("Clear the preview pose before making a squeeze slider.");

    // Solve in the reference's NIF coordinates. A skin or node transform can differ on each piece.
    const auto bodyToGlobal = ConformTransform(body);
    if (std::fabs(bodyToGlobal.scale) < 1e-8f)
        return OpResult::Fail("The reference has zero scale.");
    const Vector3 up = bodyToGlobal.rotation[2] * (bodyToGlobal.scale < 0 ? -1.f : 1.f);
    const auto globalToBody = bodyToGlobal.InverseTransform();
    auto toBody = [&](NiShape* shape) {
        return globalToBody.ComposeTransforms(ConformTransform(shape));
    };
    std::vector<Vector3> bodyVerts, coverVerts;
    std::vector<Triangle> bodyTris, coverTris;
    project.GetMorphedVerts(body, bodyVerts);
    body->GetTriangles(bodyTris);
    std::vector<Vector3> restBody, sourceDeltas;
    struct Cuff {
        size_t index;
        std::vector<Vector3> rest, active;
    };
    std::vector<Cuff> cuffs;
    std::vector<SqueezeSource> sources(covers.size());
    std::vector<SqueezeFace> originals;
    std::vector<bool> thinFaces;
    auto thin = [&](NiShape* shape) {
        return std::find(thinStraps.begin(), thinStraps.end(), shape) != thinStraps.end();
    };
    auto load = [&](NiShape* shape, SqueezeSource& source) {
        project.GetMorphedVerts(shape, source.local);
        auto* mesh = GetMesh(shape->name.get());
        if (!mesh || static_cast<size_t>(mesh->nVerts) != source.local.size())
            return false;
        source.transform = toBody(shape);
        source.vertices.reserve(source.local.size());
        for (const auto& v : source.local)
            source.vertices.push_back(source.transform.ApplyTransform(v));
        shape->GetTriangles(source.triangles);
        source.weights = MaskOps::FixWeights(mesh);
        return true;
    };
    std::vector<bool> limb;
    MeshAnalysis::BoneWeightMap bones;
    if (area == SqueezeArea::Cuffs || area == SqueezeArea::Breasts) {
        project.GetWorkNif()->GetVertsForShape(body, restBody);
        auto* anim = project.GetWorkAnim();
        const auto it = anim->shapeBones.find(body->name.get());
        if (it != anim->shapeBones.end())
            for (const auto& name : it->second)
                bones[name] = anim->GetWeightsPtr(body->name.get(), name);
    }
    for (size_t j = 0; j < covers.size(); ++j) {
        NiShape* shape = covers[j];
        if (!shape || shape == body)
            return OpResult::Fail("The reference can't press into itself.");
        auto& source = sources[j];
        if (!load(shape, source))
            return OpResult::Fail("Missing or outdated mesh for " + shape->name.get());
        std::vector<Vector3> verts;
        std::vector<Triangle> tris;
        std::vector<Vector3> rest;
        if (area == SqueezeArea::Cuffs) {
            project.GetWorkNif()->GetVertsForShape(shape, rest);
            if (rest.size() != source.vertices.size())
                return OpResult::Fail("Missing rest mesh for " + shape->name.get());
        }
        std::vector<bool> selected;
        if (!SqueezeSurface(source, verts, tris, rest, area, options, selected, j, originals))
            return OpResult::Fail("Invalid triangles or more than 65535 pressure vertices on " + shape->name.get());
        if (skinPatch)
            skinPatch->pressingFaces.push_back(std::move(selected));
        if (verts.empty())
            continue;
        if (area == SqueezeArea::Cuffs) {
            for (auto& v : rest)
                v = source.transform.ApplyTransform(v);
            cuffs.push_back({j, std::move(rest), std::move(verts)});
        }
        else if (!MeshAnalysis::AppendSurface(verts, tris, coverVerts, coverTris))
            return OpResult::Fail("More than 65535 vertices in the pressing surfaces.");
        else if (!thinStraps.empty())
            thinFaces.resize(coverTris.size(), thin(shape));
    }
    if (coverTris.empty() && cuffs.empty())
        return OpResult::Fail(area == SqueezeArea::OpenEdges ? "No unmasked open edges. Check the masks or use Whole surface."
                                                              : "No pressure area. Unmask a pressing surface on at least one shape.");

    SqueezeLattice defaults;
    auto& cage = lattice ? *lattice : defaults;
    auto* reference = GetMesh(body->name.get());
    if (!reference || static_cast<size_t>(reference->nVerts) != bodyVerts.size())
        return OpResult::Fail("Missing or outdated mesh for " + body->name.get());
    auto bodyWeights = MaskOps::FixWeights(reference);
    std::vector<float> influence;
    if (area == SqueezeArea::Lattice) {
        if (!std::isfinite(cage.expansion) || cage.expansion < 0 || !std::isfinite(cage.falloff) || cage.falloff <= 0)
            return OpResult::Fail("Select a pressing surface and a positive lattice falloff.");
        for (const auto& t : bodyTris)
            if (std::max({t.p1, t.p2, t.p3}) >= bodyVerts.size())
                return OpResult::Fail("Invalid triangle in the reference.");
        // Fold only the bounds. Contact and masks stay on their original side.
        AdaptiveShrinkwrap::Grid grid;
        if (cage.mirrorX) {
            // World X = scale * dot(rotation[0], point) + translation.x.
            cage.normal = bodyToGlobal.rotation[0];
            cage.plane = -bodyToGlobal.translation.x / bodyToGlobal.scale;
            auto folded = coverVerts;
            for (auto& p : folded)
                if (cage.normal.dot(p) < cage.plane)
                    p = cage.Reflect(p);
            grid = AdaptiveShrinkwrap::FitGrid(folded);
        }
        else
            grid = AdaptiveShrinkwrap::FitGrid(coverVerts);
        grid.center += cage.offset;
        grid.falloff = cage.falloff;
        for (int k = 0; k < 3; k++) {
            grid.dimensions[k] = (grid.dimensions[k] + 2 * cage.expansion) * cage.scale[k];
            if (!std::isfinite(grid.center[k]) || !std::isfinite(grid.dimensions[k]) || grid.dimensions[k] <= 0 || !std::isfinite(cage.degrees[k]))
                return OpResult::Fail("Invalid squeeze lattice size or placement.");
        }
        grid.SetRotationDegrees(cage.degrees);
        cage.grid = grid;
    }
    // The unpatched path evaluates this once, on the full reference. With
    // a patch the first pass selects faces only. Re-evaluate pressure at
    // every sample of the cropped mesh, including its inherited vertices.
    // A local crop may be concave even when the full reference is convex.
    const float normalSign = skinPatch ? ClippingFixer::OutwardSign(bodyVerts, bodyTris) : 0.f;
    std::vector<float> pressureWeights;
    const bool masked = std::any_of(sources.begin(), sources.end(), [](const auto& s) { return !s.weights.empty(); });
    std::vector<MeshDeform::ContactOrigin> origins;
    // The body and its subdivided patch each have one fixed set of
    // vertex positions for the entire solve. Reuse their seam groups.
    MeshAnalysis::WeldGroups bodyWelds, patchWelds;
    if (skinPatch || !bodyWeights.empty())
        bodyWelds = MeshAnalysis::CoincidentGroups(bodyVerts, options.weldDistance);
    // UV copies must move together. Honor the strongest mask before
    // selecting the patch and interpolating its midpoint weights.
    if (!bodyWeights.empty()) {
        for (const auto& seam : bodyWelds) {
            float weight = 1.f;
            for (int i : seam)
                weight = std::min(weight, bodyWeights[i]);
            for (int i : seam)
                bodyWeights[i] = weight;
        }
    }
    auto pressure = [&](const MeshDeform::ContactSurface* patch, const std::vector<float>& mask) -> OpResult {
        auto* seeds = skinPatch && !patch ? &skinPatch->keep : nullptr;
        MeshDeform::ContactSampling sampling;
        if (skinPatch || !bodyWeights.empty())
            sampling.welds = patch ? &patchWelds : &bodyWelds;
        sampling.midpointSeeds = seeds;
        if (!thinFaces.empty())
            sampling.thinFaces = &thinFaces;
        sampling.origins = !seeds && (skinPatch || masked) ? &origins : nullptr;
        if (seeds && area == SqueezeArea::Lattice)
            sampling.inside = [&](const Vector3& p) { return cage.Influence(p) > 0; };
        const auto& points = patch ? patch->points : bodyVerts;
        const auto& faces = patch ? patch->triangles : bodyTris;
        if (area == SqueezeArea::Cuffs) {
            sourceDeltas.assign(points.size(), Vector3());
            limb.assign(points.size(), false);
            pressureWeights.assign(points.size(), 0.f);
            for (const auto& piece : cuffs) {
                const auto& source = sources[piece.index];
                std::vector<bool> region;
                const auto cuff = MeshDeform::CuffDeltas(restBody, bodyVerts, bodyTris, bones, piece.rest, piece.active, options, &region, patch, thin(covers[piece.index]));
                if (cuff.empty())
                    return OpResult::Fail("No close-fitting upper arm or thigh cuff on " + covers[piece.index]->name.get() + ". Check the reference weights or use Unmasked area.");
                std::vector<float> freedom;
                if (!source.weights.empty()) {
                    // Include exposed skin beyond the rim. Keep each sleeve's
                    // selection separate until its own pressure is masked.
                    std::vector<Vector3> samples;
                    for (size_t i = 0; i < points.size(); ++i)
                        if (region[i])
                            samples.push_back(points[i]);
                    std::vector<bool> matched;
                    MaskTransfer::CopyMask(source.vertices, source.triangles, source.weights, samples, std::sqrt(FLT_MAX), freedom, matched);
                }
                size_t sample = 0;
                for (size_t i = 0; i < cuff.size(); i++) {
                    if (!region[i])
                        continue;
                    const float weight = freedom.empty() ? 1.f : freedom[sample++];
                    if (!weight)
                        continue;
                    limb[i] = true;
                    if (cuff[i].length2() * weight * weight >= sourceDeltas[i].length2() * pressureWeights[i] * pressureWeights[i]) {
                        sourceDeltas[i] = cuff[i];
                        pressureWeights[i] = weight;
                    }
                }
            }
        }
        else if (area == SqueezeArea::Breasts) {
            sourceDeltas = MeshDeform::BreastDeltas(restBody, bodyVerts, bodyTris, bones, coverVerts, coverTris, options, patch, up, sampling);
            if (sourceDeltas.empty())
                return OpResult::Fail("No contact with a breast region. Check the reference breast weights and the selected shapes.");
        }
        else {
            auto morph = MeshDeform::MakeContactMorph(points, faces, coverVerts, coverTris, nullptr, options, normalSign, sampling);
            if (area == SqueezeArea::Lattice)
                influence = SqueezeInfluence(cage, points, faces, coverVerts, coverTris, options, seeds, patch != nullptr);
            if (!morph.covered)
                return OpResult::Fail("No contact found. Check the pressing shapes or increase the contact distance.");
            if (area == SqueezeArea::Lattice) {
                bool contact = false;
                for (size_t i = 0; i < influence.size(); i++) {
                    if (influence[i] <= 0 || (!mask.empty() && !mask[i]))
                        morph.deltas[i] = {};
                    else if (morph.edgeDistance[i] >= 0)
                        contact = true;
                }
                if (!contact)
                    return OpResult::Fail("No unmasked contact inside the lattice. Check the masks or adjust the cage.");
            }
            sourceDeltas = std::move(morph.deltas);
        }
        return {};
    };
    auto result = pressure(nullptr, bodyWeights);
    if (!result.ok && (!skinPatch || std::none_of(skinPatch->keep.begin(), skinPatch->keep.end(), [](bool seed) { return seed; })))
        return result;

    const bool compensate = skinPatch && options.compensatePatch;
    MeshDeform::UntangleOptions repair;
    repair.weldDistance = options.weldDistance;
    // A lifted fold can span several fine rings. Expand only while
    // inverted triangles remain, keeping the rim and masks locked.
    if (compensate)
        repair.maxRings = 16;
    const bool thinPatch = skinPatch && std::any_of(thinFaces.begin(), thinFaces.end(), [](bool strap) { return strap; });
    UndoStateProject edit;
    auto addShape = [&](NiShape* shape, const std::vector<Vector3>& verts, const std::vector<Triangle>& tris, std::vector<Vector3>& deltas) {
        UndoStateShape change;
        change.shapeName = shape->name.get();
        std::vector<Vector3> moved = verts;
        for (size_t i = 0; i < verts.size(); i++) {
            if (shape == body && !bodyWeights.empty())
                deltas[i] *= bodyWeights[i];
            if (skinPatch)
                deltas[i].clampEpsilon();
            if (!deltas[i].IsZero(true)) {
                change.restDiffs[static_cast<int>(i)] = deltas[i];
                moved[i] += deltas[i];
            }
        }
        auto flips = MeshAnalysis::CountFlippedTriangles(verts, moved, tris);
        if (flips && compensate) {
            // A steep lift can fold a follower. Keep stationary vertices locked.
            std::vector<float> movable(verts.size());
            for (const auto& entry : change.restDiffs)
                movable[entry.first] = 1;
            MeshDeform::UntangleFlips(verts, moved, tris, &movable, repair);
            for (auto& [i, delta] : change.restDiffs) {
                const auto before = verts[i] + delta;
                if (moved[i].x == before.x && moved[i].y == before.y && moved[i].z == before.z)
                    continue;
                delta = moved[i] - verts[i];
                delta.clampEpsilon();
                moved[i] = verts[i] + delta;
            }
            flips = MeshAnalysis::CountFlippedTriangles(verts, moved, tris);
        }
        if (flips)
            return OpResult::Fail("Squeeze flips triangles on " + change.shapeName + ". Reduce depth or bulge, or increase the smoothing radius.");
        if (!change.restDiffs.empty())
            edit.usss.push_back(std::move(change));
        return OpResult{};
    };

    const bool isCuff = area == SqueezeArea::Cuffs;
    const bool adjust = options.upperBulge != 1 || (!isCuff && options.lowerBulge != 1);
    const bool affectBody = skinPatch && options.affectBody;
    if ((affectBody && (!std::isfinite(options.bodyGap) || options.bodyGap < 0)) ||
        (compensate && !std::isfinite(options.extraLift)))
        return OpResult::Fail("Invalid skin patch offset.");
    if (skinPatch && (!std::isfinite(options.patchCutoff) || options.patchCutoff < 0))
        return OpResult::Fail("Invalid skin patch movement threshold.");
    std::vector<Vector3> fine;
    std::vector<float> freedom;
    std::vector<bool> border;
    auto lockRim = [&](const SqueezePatch& patch) {
        border = MeshAnalysis::NearOpenEdges(fine, patch.triangles, 0, patchWelds);
        for (size_t i = 0; i < fine.size(); ++i)
            if (border[i])
                freedom[i] = 0;
    };
    if (skinPatch) {
        auto& patch = *skinPatch;
        if (!CropSqueezePatch(patch, bodyVerts, bodyTris, sourceDeltas, limb, influence, bodyWeights, radius, bodyWelds, project.GetWorkNif()->GetTriangleLimit()))
            return OpResult::Fail("The subdivided patch is empty or exceeds the NIF limits. Check the mask or select a smaller area.");
        if (restBody.empty())
            project.GetWorkNif()->GetVertsForShape(body, restBody);
        if (restBody.size() != bodyVerts.size())
            return OpResult::Fail("Missing rest mesh for the reference.");
        const auto inset = PatchNormals(restBody, bodyTris, 0, options.weldDistance == 1e-4f && restBody == bodyVerts ? &bodyWelds : nullptr);
        for (const auto& [a, b] : patch.parents) {
            fine.push_back((bodyVerts[a] + bodyVerts[b]) * .5f);
            patch.positions.push_back(fine.back() - (inset[a] + inset[b]) * (.5f * SqueezePatchInset));
            freedom.push_back(bodyWeights.empty() ? 1.f : (bodyWeights[a] + bodyWeights[b]) * .5f);
        }
        patchWelds = MeshAnalysis::CoincidentGroups(fine, options.weldDistance);
        lockRim(patch);
        const MeshDeform::ContactSurface surface{fine, patch.triangles, patch.parents, normalSign};
        result = pressure(&surface, freedom);
        if (!result.ok)
            return result;
    }
    const auto& surface = skinPatch ? fine : bodyVerts;
    const auto& faces = skinPatch ? skinPatch->triangles : bodyTris;
    if (!isCuff && masked)
        pressureWeights = SqueezeFreedom(sources, surface, originals, origins, std::max(options.contactDistance, options.tentDistance), options.weldDistance);
    for (size_t i = 0; i < pressureWeights.size(); ++i)
        if (!pressureWeights[i]) {
            sourceDeltas[i] = {};
            if (skinPatch)
                freedom[i] = 0;
        }
    const auto& mask = skinPatch ? freedom : bodyWeights;
    std::vector<Vector3> normals;
    if (skinPatch || adjust)
        normals = PatchNormals(surface, faces, normalSign, skinPatch && options.weldDistance == 1e-4f ? &patchWelds : nullptr);
    std::vector<MeshDeform::BulgeSample> bulge;
    if (adjust) {
        if (!std::isfinite(options.upperBulge) || !std::isfinite(options.lowerBulge) || options.upperBulge < 0 || options.lowerBulge < 0)
            return OpResult::Fail("Invalid bulge multiplier.");
        bulge = SqueezeBulges(surface, normals, sourceDeltas, coverVerts, coverTris, up, options);
    }
    // A garment can cross a tight fold whose two sides have opposing
    // normals. Transfer lift and clearance along the smoothed contact direction.
    const bool smooth = (compensate && !isCuff) || (affectBody && (area == SqueezeArea::Breasts || thinPatch));
    auto smoothNormals = smooth ? normals : std::vector<Vector3>{};
    const MeshDeform::ContactSampler sampler(surface, faces, radius);
    auto motion = sampler.Sample(sourceDeltas, surface, bulge, smooth ? &smoothNormals : nullptr);
    for (size_t i = 0; i < pressureWeights.size(); ++i)
        motion[i] *= pressureWeights[i];
    for (size_t i = 0; i < influence.size(); ++i)
        motion[i] *= influence[i];

    std::vector<size_t> removed;
    std::vector<Vector3> lift;
    if (!skinPatch) {
        result = addShape(body, bodyVerts, bodyTris, motion);
        if (!result.ok)
            return result;
        if (edit.usss.empty())
            return OpResult::Fail("No reference vertices moved. Check the mask and depth.");
    }
    else {
        auto& patch = *skinPatch;
        if (options.patchCutoff > 0) {
            removed = TrimSqueezePatch(patch, bodyTris, motion, freedom, bodyWelds, options.patchCutoff, compensate);
            if (faces.empty())
                return OpResult::Fail("No skin patch reaches the movement threshold. Lower it or disable Trim skin patch.");
            if (!removed.empty()) {
                for (size_t i : removed)
                    freedom[i] = 0;
                lockRim(patch);
            }
        }
        if ((compensate && !removed.empty()) || (affectBody && !compensate && thinPatch))
            EaseSqueezeRim(surface, faces, patchWelds, border, motion, SqueezePatchInset + options.bodyGap, compensate, freedom);
        for (size_t i = 0; i < origins.size(); ++i) {
            if (!freedom[i] || origins[i].sample != static_cast<int>(i) || sourceDeltas[i].IsZero())
                continue;
            const auto& face = originals[origins[i].face];
            patch.pressingFaces[face.shape][face.triangle] = true;
        }
        patch.pressure.resize(bodyVerts.size());
        patch.heat.resize(surface.size());
        std::vector<float> response(surface.size());
        for (size_t i = 0; i < surface.size(); ++i) {
            if (freedom[i] && (limb.empty() || limb[i]))
                response[i] = (influence.empty() ? 1.f : influence[i]) * (pressureWeights.empty() ? 1.f : pressureWeights[i]);
            patch.heat[i] = motion[i].dot(normals[i]) * freedom[i];
        }
        if (smooth) {
            // Move fine detail together instead of pulling it apart at the tip.
            normals = std::move(smoothNormals);
            for (auto& normal : normals)
                normal.Normalize();
        }
        if (compensate) {
            // Keep the groove and bulge together. Use half the smoothing
            // radius for the transition without extending the lift's reach.
            const float width = options.depthWidth + options.bulgeWidth + .5f * radius;
            const float fade = std::max(radius, 2 * options.bulgeWidth) + .5f * radius;
            lift = MeshDeform::PatchLift(surface, faces, normals, motion, response, width, fade,
                                         2 * SqueezePatchInset + options.extraLift, patchWelds);
        }

        auto active = patch.positions;
        for (size_t i = 0; i < surface.size(); ++i) {
            if (!lift.empty()) {
                motion[i] += lift[i];
                lift[i] *= freedom[i];
            }
            response[i] *= freedom[i];
            motion[i] *= freedom[i];
            motion[i].clampEpsilon();
            active[i] += motion[i];
        }
        // A groove can fold small triangles at a locked rim even without
        // compensation. Transfer just the local repair along with any lift.
        const auto fixedPatch = MeshDeform::UntangleFlips(patch.positions, active, faces, &response, repair);
        if (fixedPatch.flippedAfter)
            return OpResult::Fail("Squeeze flips subdivided skin triangles. Reduce depth or bulge, or increase the smoothing radius.");
        if (fixedPatch.flippedBefore) {
            if (lift.empty())
                lift.resize(surface.size());
            for (size_t i = 0; i < surface.size(); ++i) {
                const auto before = patch.positions[i] + motion[i];
                if (active[i].x == before.x && active[i].y == before.y && active[i].z == before.z)
                    continue;
                auto fixed = active[i] - patch.positions[i];
                fixed.clampEpsilon();
                lift[i] += fixed - motion[i];
                motion[i] = fixed;
                active[i] = patch.positions[i] + fixed;
            }
            if (MeshAnalysis::CountFlippedTriangles(patch.positions, active, faces))
                return OpResult::Fail("The corrected skin patch still folds. Reduce depth or bulge, or increase the smoothing radius.");
        }

        // The preview uses the fine mesh. Keep its original indices as a
        // reference proxy for the heatmap.
        auto& proxy = edit.usss.emplace_back();
        proxy.shapeName = body->name.get();
        bool moved = false;
        for (size_t i = 0; i < surface.size(); ++i) {
            moved |= !motion[i].IsZero();
            const auto [a, b] = patch.parents[i];
            if (a == b) {
                patch.pressure[a] = patch.heat[i];
                if (!motion[i].IsZero())
                    proxy.restDiffs[a] = motion[i];
            }
        }
        if (!moved)
            return OpResult::Fail("No skin patch vertices moved. Check the mask and depth.");
        patch.deltas = std::move(motion);
        if (affectBody) {
            result = RecessSqueezeBody(patch, bodyVerts, bodyTris, response, normals, options, area, bodyWelds, freedom);
            if (!result.ok)
                return result;
        }
    }
    const auto& surfaceDeltas = skinPatch ? skinPatch->deltas : motion;
    for (size_t i = 0; i < mask.size(); ++i)
        sourceDeltas[i] *= mask[i];
    std::vector<Vector3> weighted;
    std::optional<MeshDeform::Clearance> clearance;
    std::unordered_set<NiShape*> seen;
    for (NiShape* shape : followers) {
        if (!seen.insert(shape).second)
            continue;
        if (!shape || shape == body)
            return OpResult::Fail("The reference can't follow itself.");
        const auto it = std::find(covers.begin(), covers.end(), shape);
        const bool pressing = it != covers.end();
        SqueezeSource follower;
        if (!pressing && !load(shape, follower))
            return OpResult::Fail("Missing or outdated mesh for " + shape->name.get());
        const auto& source = pressing ? sources[it - covers.begin()] : follower;
        const auto& points = source.vertices;
        const auto& weights = source.weights;
        if (std::fabs(source.transform.scale) < 1e-8f)
            return OpResult::Fail("Can't move a shape with zero scale: " + shape->name.get());
        const MatTransform inverse = source.transform.InverseTransform();
        // Pressing shapes have their own mask. Separate followers inherit pressure once.
        if (!pressing && !pressureWeights.empty() && weighted.empty()) {
            weighted = sourceDeltas;
            for (size_t i = 0; i < weighted.size(); ++i)
                weighted[i] *= pressureWeights[i];
        }
        const auto& field = pressing || weighted.empty() ? sourceDeltas : weighted;
        auto deltas = sampler.Sample(field, points, bulge);
        // Apply follower masks before clearance and before transferring a
        // compensated lift, which already includes the pressing mask.
        for (size_t i = 0; i < weights.size(); ++i)
            deltas[i] *= weights[i];
        if (area == SqueezeArea::Lattice)
            for (size_t i = 0; i < points.size(); i++)
                deltas[i] *= cage.Influence(points[i]);
        if (!lift.empty()) {
            // Transfer the same lift in reference space, before converting back
            // to each garment's coordinates. Do not smooth or mask it twice.
            const float reach = std::max({radius, options.contactDistance, options.tentDistance});
            const auto hits = MeshAnalysis::ClosestSurfacePoints(surface, faces, points, reach);
            for (size_t i = 0; i < hits.size(); ++i) {
                const auto& h = hits[i];
                if (h.triangle < 0)
                    continue;
                const auto& t = faces[h.triangle];
                float fade = std::min(1.0f, 4 * (1 - h.distance / reach));
                if (!influence.empty()) {
                    // The source already fades. Limit a follower farther outside without fading twice.
                    const float weight = influence[t.p1] * h.u + influence[t.p2] * h.v + influence[t.p3] * h.w;
                    if (weight <= 0)
                        continue;
                    fade *= std::min(1.f, cage.Influence(points[i]) / weight);
                }
                if (!weights.empty()) {
                    float inherited = 1.f;
                    if (pressing && !pressureWeights.empty())
                        inherited = pressureWeights[t.p1] * h.u + pressureWeights[t.p2] * h.v + pressureWeights[t.p3] * h.w;
                    if (!weights[i] || inherited <= 0)
                        continue;
                    fade *= std::min(1.f, weights[i] / inherited);
                }
                deltas[i] += (lift[t.p1] * h.u + lift[t.p2] * h.v + lift[t.p3] * h.w) * fade;
            }
        }
        const bool checkFaces = isCuff || (pressing && thin(shape));
        if (checkFaces || skinPatch || area == SqueezeArea::Breasts) {
            if (!clearance)
                clearance.emplace(surface, faces, surfaceDeltas, radius, normalSign);
            if (checkFaces)
                clearance->FitCuff(points, source.triangles, deltas);
            else
                clearance->Restore(points, deltas, true);
        }
        for (Vector3& delta : deltas)
            delta = inverse.ApplyTransformToDiff(delta);
        result = addShape(shape, source.local, source.triangles, deltas);
        if (!result.ok)
            return result;
    }

    // The contact sampler and follower fields share the original indices.
    // Compact only the final preview/slider data once all followers are done.
    if (!removed.empty()) {
        auto& patch = *skinPatch;
        ApplyMapToTriangles(patch.triangles, GenerateIndexCollapseMap(removed, patch.parents.size()));
        EraseVectorIndices(patch.parents, removed);
        EraseVectorIndices(patch.positions, removed);
        EraseVectorIndices(patch.deltas, removed);
        EraseVectorIndices(patch.heat, removed);
    }
    state = std::move(edit);
    return {};
}
