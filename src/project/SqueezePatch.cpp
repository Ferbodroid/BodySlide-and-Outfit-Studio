/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#include "SqueezePatch.h"
#include "components/ClippingFixer.h"
#include "components/Squeeze.h"
#include "NifUtil.hpp"

#include <algorithm>
#include <cmath>

using namespace nifly;

bool SqueezePatch::Overlaps(const std::vector<bool>& covered) const {
    // A narrow strap can move only the new midpoint of a body edge.
    for (size_t i = 0; i < parents.size(); ++i) {
        const auto [a, b] = parents[i];
        if (((a < covered.size() && covered[a]) || (b < covered.size() && covered[b]))
            && ((i < heat.size() && heat[i] != 0) || (i < deltas.size() && !deltas[i].IsZero())))
            return true;
    }
    return false;
}

namespace SqueezeGeometry {

std::vector<Vector3> PatchNormals(const std::vector<Vector3>& verts, const std::vector<Triangle>& tris, float normalSign,
                                  const MeshAnalysis::WeldGroups* welds) {
    // Give both sides of a split UV seam the same direction for the inset and midpoint correction.
    auto normals = ClippingFixer::OutwardVertexNormals(verts, tris, normalSign);
    const auto groups = welds ? MeshAnalysis::WeldGroups{} : MeshAnalysis::CoincidentGroups(verts, 1e-4f);
    for (const auto& seam : welds ? *welds : groups) {
        Vector3 normal;
        for (int i : seam)
            normal += normals[i];
        normal.Normalize();
        for (int i : seam)
            normals[i] = normal;
    }
    return normals;
}

// Crop before splitting so the temporary contact mesh also fits 16-bit indices
// on a dense reference. Leave UV seam copies as separate vertices.
static bool BuildPatchSurface(SqueezePatch& patch, const std::vector<Triangle>& tris, size_t triangleLimit) {
    std::vector<uint16_t> local(patch.keep.size());
    for (size_t i = 0; i < patch.keep.size(); ++i)
        if (patch.keep[i]) {
            local[i] = static_cast<uint16_t>(patch.parents.size());
            patch.parents.emplace_back(i, i);
        }

    std::unordered_map<Edge, uint16_t> mids;
    auto midpoint = [&](uint16_t a, uint16_t b) {
        const auto key = PatchEdge(a, b);
        auto [it, added] = mids.emplace(key, static_cast<uint16_t>(patch.parents.size()));
        if (added)
            patch.parents.push_back(key);
        return it->second;
    };
    for (const auto& t : tris) {
        const auto a = t.p1, b = t.p2, c = t.p3;
        if (!patch.keep[a] || !patch.keep[b] || !patch.keep[c])
            continue;
        const auto ab = midpoint(a, b), bc = midpoint(b, c), ca = midpoint(c, a);
        if (patch.parents.size() > NifFile::GetVertexLimit() || patch.triangles.size() + 4 > triangleLimit)
            return false;
        patch.triangles.emplace_back(local[a], ab, ca);
        patch.triangles.emplace_back(local[b], bc, ab);
        patch.triangles.emplace_back(local[c], ca, bc);
        patch.triangles.emplace_back(ab, bc, ca);
    }
    return !patch.triangles.empty();
}

// Use the coarse field only to find the footprint. Keep a stationary rim
// and, for cuffs, some overlap under the garment on the compressed side.
bool CropSqueezePatch(SqueezePatch& patch, const std::vector<Vector3>& body, const std::vector<Triangle>& tris,
                      const std::vector<Vector3>& source, const std::vector<bool>& limb,
                      const std::vector<float>& influence, const std::vector<float>& mask,
                      float radius, const MeshAnalysis::WeldGroups& welds, size_t triangleLimit) {
    auto& keep = patch.keep;
    keep.resize(body.size());
    const auto boundary = MeshAnalysis::NearOpenEdges(body, tris, 0, welds);
    const auto motion = MeshDeform::ContactSampler(body, tris, radius).Sample(source, body);
    const auto normals = limb.empty() ? std::vector<Vector3>{} : PatchNormals(body, tris, 0, &welds);
    for (size_t i = 0; i < body.size(); ++i)
        keep[i] = !boundary[i] && (mask.empty() || mask[i] > 0) && (limb.empty() || limb[i])
                  && (keep[i] || ((influence.empty() || influence[i] > 0) && !motion[i].IsZero(true)));
    for (int ring = 0; ring < (limb.empty() ? 1 : 3); ++ring) {
        auto seeds = keep;
        if (ring > 0)
            for (size_t i = 0; i < seeds.size(); ++i)
                seeds[i] = seeds[i] && limb[i] && (ring == 1 || source[i].dot(normals[i]) < 0);
        for (const auto& t : tris) {
            if (std::max({t.p1, t.p2, t.p3}) >= keep.size())
                return false;
            if (seeds[t.p1] || seeds[t.p2] || seeds[t.p3])
                keep[t.p1] = keep[t.p2] = keep[t.p3] = true;
        }
    }
    return BuildPatchSurface(patch, tris, triangleLimit);
}

// Threshold the solved, masked movement before lift or body clearance. Keep
// a ring of whole reference faces so even a midpoint-only groove has a rim.
std::vector<size_t> TrimSqueezePatch(SqueezePatch& patch, const std::vector<Triangle>& tris,
                                     const std::vector<Vector3>& motion, const std::vector<float>& freedom,
                                     const MeshAnalysis::WeldGroups& welds, float cutoff, bool compensate) {
    std::vector<bool> seeds(patch.keep.size());
    for (size_t i = 0; i < motion.size(); ++i) {
        if ((motion[i] * freedom[i]).length2() < cutoff * cutoff)
            continue;
        const auto [a, b] = patch.parents[i];
        seeds[a] = seeds[b] = true;
    }
    // Lift can extend past the groove. Leave a second ring for it to
    // taper to the fixed border, including across split UV seams.
    std::vector<bool> keep(seeds.size());
    for (int ring = 0; ring < (compensate ? 2 : 1); ++ring) {
        if (ring)
            seeds = keep;
        for (const auto& seam : welds)
            if (std::any_of(seam.begin(), seam.end(), [&](int i) { return seeds[i]; }))
                for (int i : seam)
                    seeds[i] = true;
        for (const auto& t : tris)
            if (patch.keep[t.p1] && patch.keep[t.p2] && patch.keep[t.p3] && (seeds[t.p1] || seeds[t.p2] || seeds[t.p3]))
                keep[t.p1] = keep[t.p2] = keep[t.p3] = true;
    }

    // Each of the four children references all three original corners
    // through its parents. Delete the entire family or keep all four.
    auto retained = [&](uint16_t i) {
        const auto [a, b] = patch.parents[i];
        return keep[a] && keep[b];
    };
    auto& faces = patch.triangles;
    faces.erase(std::remove_if(faces.begin(), faces.end(), [&](const Triangle& t) {
        return !retained(t.p1) || !retained(t.p2) || !retained(t.p3);
    }), faces.end());
    patch.keep.swap(keep);

    // An edge can lose both its faces even when both endpoints survive.
    std::vector<bool> used(motion.size());
    for (const auto& t : faces)
        used[t.p1] = used[t.p2] = used[t.p3] = true;
    std::vector<size_t> removed;
    for (size_t i = 0; i < used.size(); ++i)
        if (!used[i])
            removed.push_back(i);
    return removed;
}

// At a fixed rim a coarse edge has only one movable endpoint to clear
// its squeezed midpoint. Ease the first two half-edges when the required
// inward step is too large for the available edge length.
void EaseSqueezeRim(const std::vector<Vector3>& points, const std::vector<Triangle>& faces,
                    const MeshAnalysis::WeldGroups& welds, const std::vector<bool>& border,
                    const std::vector<Vector3>& motion, float gap, bool taperLift, std::vector<float>& freedom) {
    std::vector<float> fade(points.size(), 1.f);
    for (size_t i = 0; i < points.size(); ++i)
        if (border[i])
            fade[i] = 0;
    // Two reference rings give four subdivided steps. Fade the combined
    // motion so that both the groove and its lift meet the body smoothly.
    const int steps = taperLift ? 4 : 2;
    for (int pass = 0; pass < steps; ++pass) {
        auto next = fade;
        auto edge = [&](int a, int b) {
            if (fade[a] == fade[b])
                return;
            float change = 1.f / steps;
            if (!taperLift) {
                const float step = gap + std::max(motion[a].length(), motion[b].length());
                change = points[a].DistanceTo(points[b]) / (2 * step);
            }
            next[a] = std::min(next[a], fade[b] + change);
            next[b] = std::min(next[b], fade[a] + change);
        };
        for (const auto& t : faces) {
            edge(t.p1, t.p2);
            edge(t.p2, t.p3);
            edge(t.p3, t.p1);
        }
        for (const auto& seam : welds) {
            float weight = 1;
            for (int i : seam)
                weight = std::min(weight, next[i]);
            for (int i : seam)
                next[i] = weight;
        }
        fade.swap(next);
    }
    for (size_t i = 0; i < freedom.size(); ++i) {
        const float t = fade[i];
        freedom[i] *= taperLift ? t * t * (3 - 2 * t) : t;
    }
}

// The body has no midpoint vertices. An inward curve between two samples
// must clear the whole coarse edge, including when one end is stationary.
OpResult RecessSqueezeBody(SqueezePatch& patch, const std::vector<Vector3>& body, const std::vector<Triangle>& tris,
                           const std::vector<float>& response, const std::vector<Vector3>& normals,
                           const MeshDeform::ContactMorphOptions& options, SqueezeArea area,
                           const MeshAnalysis::WeldGroups& welds, const std::vector<float>& freedom) {
    std::vector<size_t> local(body.size());
    std::vector<float> recess(body.size());
    for (size_t i = 0; i < patch.parents.size(); ++i) {
        const auto [a, b] = patch.parents[i];
        if (a == b) {
            local[a] = i;
            continue;
        }
        if (!response[i])
            continue;
        const auto u = local[a], v = local[b];
        const float detail = (patch.deltas[i] - (patch.deltas[u] + patch.deltas[v]) * .5f).dot(normals[i]);
        if (detail >= 0)
            continue;
        // A lattice can press a midpoint harder than either endpoint, even
        // when both lie outside the cage. Only the underlying body needs
        // clearance there. Keep masked vertices and the patch rim locked.
        const bool between = area == SqueezeArea::Lattice && response[i] > .5f * (response[u] + response[v]);
        const auto& movable = between ? freedom : response;
        if (!movable[u] && !movable[v])
            continue;
        float depth = -detail;
        if (between) {
            const auto target = patch.positions[i] - (body[a] + body[b]) * .5f + patch.deltas[i];
            depth = options.bodyGap * response[i] - target.dot(normals[i]);
            if (depth <= 0)
                continue;
            // Subtract the clearance already supplied by the endpoints.
            for (auto j : {u, v}) {
                if (!movable[j])
                    continue;
                const auto end = patch.positions[j] - body[patch.parents[j].p1] + patch.deltas[j];
                depth -= .5f * (options.bodyGap * response[j] - end.dot(normals[j])) * normals[j].dot(normals[i]);
            }
        }
        if (!movable[u] || !movable[v])
            depth *= 2;
        for (auto j : {u, v})
            if (movable[j])
                recess[patch.parents[j].p1] = std::max(recess[patch.parents[j].p1], depth / std::max(.5f, normals[j].dot(normals[i])));
    }
    for (const auto& seam : welds) {
        float depth = 0;
        for (int i : seam)
            depth = std::max(depth, recess[i]);
        for (int i : seam)
            recess[i] = depth;
    }
    auto moved = body;
    for (size_t i = 0; i < body.size(); ++i) {
        if (!patch.keep[i])
            continue;
        const auto j = local[i];
        const auto& delta = patch.deltas[j];
        if (!response[j] && !(area == SqueezeArea::Lattice && freedom[j] && recess[i] > 0))
            continue;
        if (!recess[i] && delta.IsZero())
            continue;
        const auto& normal = normals[j];
        // Only the extra gap fades. The patch's fixed inset can point in a
        // different direction from the smoothed normal near the breast tip.
        const auto target = patch.positions[j] - body[i] + delta;
        const float gap = options.bodyGap * response[j] + recess[i];
        const float required = gap - target.dot(normal);
        if (required <= 0)
            continue;
        auto movement = area == SqueezeArea::Breasts && delta.dot(normal) < 0 ? target - normal * gap : normal * -required;
        movement.clampEpsilon();
        if (!movement.IsZero()) {
            patch.bodyDiffs.emplace(i, movement);
            moved[i] += movement;
        }
    }
    if (MeshAnalysis::CountFlippedTriangles(body, moved, tris))
        return OpResult::Fail("The body gap flips reference triangles. Reduce the gap or squeeze depth.");
    return {};
}

} // namespace SqueezeGeometry

using namespace SqueezeGeometry;

// Reuse mesh refinement for UVs, bones and every existing slider. Its edge
// iteration order can differ from the contact mesh, so match by source edge.
static bool RefineSqueezePatch(OutfitProject& project, NiShape* patch, std::vector<float>& mask, const SqueezePatch& plan) {
    auto mesh = Mesh::CreateFromShape(project.GetWorkNif(), patch->name.get());
    const size_t originalCount = patch->GetNumVertices();
    if (!mesh || !originalCount || originalCount > plan.parents.size() || plan.triangles.size() != 4ull * patch->GetNumTriangles())
        return false;
    mesh->CalcWeldVerts();
    std::vector<bool> all(patch->GetNumVertices(), true);
    UndoStateShape refine;
    // Flat midpoints stay below the idle body as its sliders change.
    std::vector<Edge> parents;
    if (!project.PrepareRefineMesh(patch, refine, all, mesh->weldVerts, true, nullptr, {}, &parents, &plan.triangles)
        || parents.size() + originalCount != plan.parents.size() || refine.addTris.size() != plan.triangles.size())
        return false;

    std::unordered_map<Edge, uint16_t> index;
    for (size_t i = originalCount; i < plan.parents.size(); ++i)
        index.emplace(plan.parents[i], static_cast<uint16_t>(i));
    for (size_t i = 0; i < parents.size(); ++i) {
        const auto [a, b] = parents[i];
        const auto it = index.find(PatchEdge(plan.parents[a].p1, plan.parents[b].p1));
        if (it == index.end())
            return false;
        refine.addVerts[i].index = it->second;
    }
    std::sort(refine.addVerts.begin(), refine.addVerts.end(), [](const auto& a, const auto& b) { return a.index < b.index; });

    // Two valid endpoints can have more distinct bones together than the
    // game allows at their midpoint. Leave original body weights alone.
    const size_t limit = project.GetBonesPerVertexLimit(patch);
    for (auto& v : refine.addVerts) {
        if (v.weights.size() <= limit)
            continue;
        std::vector<float> weights;
        for (const auto& bone : v.weights)
            weights.push_back(bone.w);
        MeshAnalysis::LimitWeights(weights, static_cast<int>(limit), 0.0f);
        for (size_t i = 0; i < weights.size(); i++)
            v.weights[i].w = weights[i];
        v.weights.erase(std::remove_if(v.weights.begin(), v.weights.end(), [](const auto& bone) { return bone.w == 0; }), v.weights.end());
    }
    project.ApplyShapeMeshUndo(patch, mask, refine, false);

    return true;
}

OpResult ProjectOperations::CreateSqueezePatch(UndoStateProject& state, const SqueezePatch& plan, const std::string& sliderName, const std::vector<NiShape*>& covers) {
    NiShape* body = project.GetBaseShape();
    if (!body || state.usss.empty() || state.usss.front().shapeName != body->name.get() || covers.empty())
        return OpResult::Fail("Prepare a skin patch on the current reference first.");

    auto* nif = project.GetWorkNif();
    const std::string name = sliderName + " Skin";
    if (sliderName.empty() || project.ValidSlider(sliderName) || project.IsValidShape(name)
        || project.TargetToShape(name) != name || project.ShapeToTarget(name) != name)
        return OpResult::Fail("Choose a unique name for the slider and its skin patch.");

    std::vector<Triangle> tris;
    body->GetTriangles(tris);
    std::vector<Vector3> verts;
    nif->GetVertsForShape(body, verts);
    if (plan.keep.size() != verts.size() || plan.pressingFaces.size() != covers.size())
        return OpResult::Fail("Prepare the skin patch again on the current reference.");
    std::unordered_map<uint16_t, float> remove;
    for (size_t i = 0; i < verts.size(); i++)
        if (!plan.keep[i])
            remove.emplace(i, 1.0f);
    if (plan.deltas.empty() || remove.empty())
        return OpResult::Fail("No local patch found. Select a smaller pressure area.");

    // A glove or stocking usually occupies a different slot from the body.
    // Only adopt a slot if the pressing pieces agree on it.
    NiVector<BSDismemberSkinInstance::PartitionInfo> slot;
    for (size_t j = 0; j < covers.size(); ++j) {
        const auto& selected = plan.pressingFaces[j];
        NiVector<BSDismemberSkinInstance::PartitionInfo> parts;
        std::vector<int> assignments;
        if (!nif->GetShapePartitions(covers[j], parts, assignments))
            continue;
        for (size_t i = 0; i < selected.size() && i < assignments.size(); ++i) {
            if (!selected[i] || assignments[i] < 0 || static_cast<size_t>(assignments[i]) >= parts.size())
                continue;
            auto& part = parts[assignments[i]];
            if (slot.empty())
                slot.push_back(part);
            else if (slot[0].partID != part.partID)
                return OpResult::Fail("Select pressing shapes with a single partition for each skin patch.");
        }
    }

    NiShape* patch = project.DuplicateShape(body, name);
    if (!patch)
        return OpResult::Fail("Could not duplicate the reference.");
    UndoStateShape trim;
    if (project.PrepareDeleteVerts(patch, remove, trim)) {
        project.DeleteShape(patch);
        return OpResult::Fail("The patch would contain no triangles.");
    }

    const auto normals = PatchNormals(verts, tris);
    for (size_t i = 0; i < verts.size(); i++)
        verts[i] -= normals[i] * SqueezePatchInset;
    nif->SetVertsForShape(patch, verts);
    std::vector<float> mask;
    project.ApplyShapeMeshUndo(patch, mask, trim, false);
    if (!RefineSqueezePatch(project, patch, mask, plan)) {
        project.DeleteShape(patch);
        return OpResult::Fail("Could not subdivide the skin patch. Check the reference for non-manifold or misoriented edges.");
    }

    // A reference edit needs its own base diff set before ApplyShapeEdits.
    if (plan.bodyDiffs.empty())
        project.activeSet.CreateSlider(sliderName);
    else
        project.AddEmptySlider(sliderName);
    TargetDataDiffs diff;
    for (size_t i = 0; i < plan.deltas.size(); ++i)
        if (!plan.deltas[i].IsZero())
            diff.emplace(i, plan.deltas[i]);
    project.SetSliderFromDiff(sliderName, patch, diff);
    project.SliderValue(sliderName) = 1.0f;
    if (!slot.empty())
        nif->SetShapePartitions(patch, slot, std::vector<int>(patch->GetNumTriangles(), 0));
    // DuplicateShape copied the NIF shader and texture set. Keep any resolved
    // material or editor texture override from the reference as well.
    auto inherit = [&](auto& cache) {
        auto it = cache.find(body->name.get());
        if (it != cache.end())
            cache.insert_or_assign(name, it->second);
    };
    if (!project.shapeTextures.count(body->name.get()))
        project.SetTextures(patch);
    inherit(project.shapeTextures);
    inherit(project.shapeMaterialFiles);
    inherit(project.shapeSFMaterials);

    // Replace the patch preview with the optional reference edit for redo.
    if (plan.bodyDiffs.empty())
        state.usss.erase(state.usss.begin());
    else
        state.usss.front().restDiffs = plan.bodyDiffs;
    state.sliderName = sliderName;
    state.undoType = UndoType::SqueezePatch;
    ApplyShapeEdits(state, false);
    project.CaptureShapeDeleteState(patch, state.deletedShapes.emplace_back());
    return {};
}

void ProjectOperations::ApplySqueezePatch(UndoStateProject& state, bool undo) {
    if (state.undoType != UndoType::SqueezePatch || state.deletedShapes.size() != 1)
        return;
    auto& backup = state.deletedShapes.front();
    if (undo) {
        auto* patch = project.GetWorkNif()->FindBlockByName<NiShape>(backup.shapeName);
        if (!patch || project.IsBaseShape(patch) || !project.ValidSlider(state.sliderName))
            return;
        // DeleteShape keeps morph data for undo. We have our own backup and
        // may create a different patch with the same name after undo.
        for (size_t i = 0; i < project.SliderCount(); i++)
            if (auto* diff = project.GetDiffSet(project.activeSet[i], patch))
                diff->clear();
        project.DeleteSlider(state.sliderName);
        project.DeleteShape(patch);
    }
    else if (!project.ValidSlider(state.sliderName) && !project.IsValidShape(backup.shapeName)) {
        if (auto* patch = project.RestoreDeletedShape(backup)) {
            auto* body = project.GetBaseShape();
            if (body && !state.usss.empty() && state.usss.front().shapeName == body->name.get())
                project.AddEmptySlider(state.sliderName);
            else
                project.activeSet.CreateSlider(state.sliderName);
            project.EnsureSliderDataLocal(state.sliderName, patch);
            ApplyShapeEdits(state, false);
            project.SliderValue(state.sliderName) = 1.0f;
        }
    }
}
