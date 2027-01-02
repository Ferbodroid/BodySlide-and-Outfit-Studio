#include "OutfitProjectFixture.h"
#include "components/ClippingFixer.h"
#include "components/MaskOps.h"

#include <catch2/catch_approx.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <cmath>

using namespace ProjectTest;

TEST_CASE("Squeeze uses the visible preset and can be undone without changing the base", "[OutfitProject][Squeeze]") {
    ProjectFixture f(1.2f);
    MeshDeform::ContactMorphOptions options;
    options.tentDistance = 0.0f;
    UndoStateProject state;
    CHECK_FALSE(f.ops.PrepareSqueeze({f.skirt}, {}, options, 2.5f, state).ok);
    REQUIRE(f.ops.SetSliderValues({{"Grow", 1.0f}}).ok);

    // Only the reference is edited unless the skirt also follows it.
    REQUIRE(f.ops.PrepareSqueeze({f.skirt}, {}, options, 2.5f, state).ok);
    REQUIRE(state.usss.size() == 1);
    CHECK(state.usss[0].shapeName == "Body");
    REQUIRE(f.ops.PrepareSqueeze({f.skirt}, {f.skirt, f.skirt}, options, 2.5f, state).ok);
    REQUIRE(state.usss.size() == 2);
    CHECK_FALSE(f.project.ValidSlider("Squeeze"));
    CHECK_FALSE(f.editor.undoHistory.CanUndo());

    state.sliderName = "Squeeze";
    f.project.AddEmptySlider(state.sliderName);
    f.ops.ApplyShapeEdits(state, false);
    REQUIRE(f.ops.SetSliderValues({{"Grow", 1.0f}, {"Squeeze", 1.0f}}).ok);
    auto height = [&](NiShape* shape) {
        std::vector<Vector3> verts;
        f.project.GetMorphedVerts(shape, verts);
        return verts[verts.size() / 2].z;
    };
    // An open plane has no inside. Check the amount and that the gap stays the same.
    const float moved = height(f.body);
    CHECK(std::fabs(moved - 1.0f) == Catch::Approx(options.depth));
    CHECK(height(f.skirt) - moved == Catch::Approx(0.2f));
    f.ops.ApplyShapeEdits(state, true);
    CHECK(height(f.body) == Catch::Approx(1.0f));
    CHECK(height(f.skirt) == Catch::Approx(1.2f));
    f.ops.ApplyShapeEdits(state, false);
    CHECK(height(f.body) == Catch::Approx(moved));
    CHECK(height(f.skirt) == Catch::Approx(moved + 0.2f));
    REQUIRE(f.ops.SetSliderValues({{"Grow", 0.0f}, {"Squeeze", 0.0f}}).ok);
    CHECK(height(f.body) == Catch::Approx(0.0f).margin(1e-6f));
    CHECK(height(f.skirt) == Catch::Approx(1.2f));
}

TEST_CASE("Squeeze respects shape transforms, masks and missing contact", "[OutfitProject][Squeeze]") {
    ProjectFixture f(5.0f);
    UndoStateProject state;
    CHECK_FALSE(f.ops.PrepareSqueeze({f.skirt}, {}, {}, 2.5f, state).ok);
    nifly::MatTransform transform;
    transform.scale = 2.0f;
    transform.translation.z = -9.8f;
    f.project.GetWorkAnim()->SetTransformShapeToGlobal(f.skirt, transform);
    Mesh* body = f.host.GetShapeMesh("Body");
    Mesh* skirt = f.host.GetShapeMesh("Skirt");
    REQUIRE(body);
    REQUIRE(skirt);
    std::vector<float> mask(body->nVerts);
    mask[0] = 1.0f;
    mask[1] = 0.5f;
    REQUIRE(MaskOps::SetMask(*body, mask));
    MeshDeform::ContactMorphOptions options;
    REQUIRE(f.ops.PrepareSqueeze({f.skirt}, {f.skirt}, options, 2.5f, state).ok);
    REQUIRE(state.usss.size() == 2);
    CHECK_FALSE(state.usss[0].restDiffs.count(0));
    CHECK(std::fabs(state.usss[0].restDiffs.at(1).z) == Catch::Approx(options.depth / 2));
    CHECK(state.usss[1].restDiffs.at(16).z == Catch::Approx(state.usss[0].restDiffs.at(1).z));

    // Locking a pressing corner also removes its contribution near the body mask.
    mask.assign(skirt->nVerts, 0.0f);
    mask[0] = 1.0f;
    REQUIRE(MaskOps::SetMask(*skirt, mask));

    REQUIRE(f.ops.PrepareSqueeze({f.skirt}, {f.skirt}, options, 2.5f, state).ok);
    REQUIRE(state.usss.size() == 2);
    CHECK_FALSE(state.usss[0].restDiffs.count(0));
    CHECK_FALSE(state.usss[1].restDiffs.count(0));
    CHECK_FALSE(state.usss[0].restDiffs.count(1));
    body->MaskFill(1.0f);
    CHECK_FALSE(f.ops.PrepareSqueeze({f.skirt}, {}, options, 2.5f, state).ok);
    CHECK(state.usss.empty());
    CHECK_FALSE(f.ops.PrepareSqueeze({}, {}, options, 2.5f, state).ok);
    CHECK_FALSE(f.ops.PrepareSqueeze({f.body}, {}, options, 2.5f, state).ok);
}

// Exercise all four correction combinations with the same contact field.
static void CheckPatchOptions(ProjectFixture& f, NiShape* shape, SqueezeArea area) {
    MeshDeform::ContactMorphOptions options;
    options.depth = .65f;
    options.upperBulge = .7f;
    options.lowerBulge = .4f;
    options.extraLift = .12f;
    options.bodyGap = .08f;
    UndoStateProject state;
    SqueezePatch plan;
    auto solve = [&](SqueezePatch* patch) {
        auto result = f.ops.PrepareSqueeze({shape}, {shape}, options, 1.5f, state, area, patch);
        INFO(result.error);
        REQUIRE(result.ok);
        REQUIRE(state.usss.size() == 2);
    };
    solve(nullptr);
    const auto ordinary = state.usss;
    options.patchCutoff = GENERATE(0.f, .05f);
    solve(&plan);
    const auto heat = plan.heat;
    REQUIRE(*std::min_element(heat.begin(), heat.end()) < 0);
    const auto raw = plan.deltas;
    const auto outfit = state.usss.back().restDiffs;
    for (bool compensate : {false, true}) {
        options.compensatePatch = compensate;
        options.affectBody = false;
        if (compensate) {
            solve(&plan);
            CHECK(plan.deltas != raw);
            CHECK(state.usss.back().restDiffs != outfit);
        }
        CHECK(plan.bodyDiffs.empty());
        // Compensated trim includes an extra transition ring. Comparing by
        // index across different footprints would compare unrelated samples.
        if (!compensate || !options.patchCutoff)
            CHECK(plan.heat == heat);
        else
            CHECK(plan.heat.size() >= heat.size());
        const auto beforeGap = plan.heat;
        const auto deltas = plan.deltas;
        const auto follower = state.usss.back().restDiffs;
        options.affectBody = true;
        solve(&plan);
        CHECK(plan.heat == beforeGap);
        CHECK(plan.deltas == deltas);
        CHECK(state.usss.back().restDiffs == follower);
        if (!compensate)
            CHECK_FALSE(plan.bodyDiffs.empty());
        const auto border = MeshAnalysis::NearOpenEdges(plan.positions, plan.triangles, 0, options.weldDistance);
        for (size_t i = 0; i < border.size(); ++i)
            if (border[i])
                CHECK(plan.deltas[i].IsZero());
    }
    // Switching patch generation off must ignore even enabled correction settings.
    solve(nullptr);
    CHECK(state.usss.front().restDiffs == ordinary.front().restDiffs);
    CHECK(state.usss.back().restDiffs == ordinary.back().restDiffs);

    // All modes must filter the pressing shape even when it isn't a follower.
    auto* mesh = f.host.GetShapeMesh(shape->name.get());
    REQUIRE(mesh);
    const std::vector<float> original(mesh->mask.get(), mesh->mask.get() + mesh->nVerts);
    mesh->MaskFill(1.f);
    for (auto* patch : {&plan, static_cast<SqueezePatch*>(nullptr)}) {
        CHECK_FALSE(f.ops.PrepareSqueeze({shape}, {}, options, 1.5f, state, area, patch).ok);
        CHECK(state.usss.empty());
    }
    REQUIRE(MaskOps::SetMask(*mesh, original));
}

TEST_CASE("A squeeze skin patch retains the reference data and saves without the body", "[OutfitProject][Squeeze]") {
    ProjectFixture f(0.1f);
    TempFolder folder;
    ProjectPathScope paths(folder.path);
    auto* nif = f.project.GetWorkNif();
    std::vector<Vector3> garment, body;
    nif->GetVertsForShape(f.skirt, garment);
    nif->GetVertsForShape(f.body, body);
    const auto bodyUVs = *nif->GetUvsForShape(f.body);
    for (auto& p : garment)
        p.x = 4.0f + 0.2f * p.x;
    nif->SetVertsForShape(f.skirt, garment);
    nifly::NiVector<nifly::BSDismemberSkinInstance::PartitionInfo> slot(1);
    slot[0].partID = 34;
    nif->SetShapePartitions(f.skirt, slot, std::vector<int>(f.skirt->GetNumTriangles(), 0));
    f.host.BuildMeshes();

    UndoStateProject state;
    MeshDeform::ContactMorphOptions options;
    options.bulgeWidth = 0.7f;
    // Check the partially masked follower in preview, on the slider and on disk.
    auto* mesh = f.host.GetShapeMesh("Skirt");
    REQUIRE(mesh);
    std::vector<float> mask(mesh->nVerts);
    mask[0] = 1.0f;
    mask[1] = 0.5f;
    REQUIRE(MaskOps::SetMask(*mesh, mask));
    const auto area = GENERATE(SqueezeArea::Surface, SqueezeArea::OpenEdges, SqueezeArea::Unmasked, SqueezeArea::Lattice);
    const bool checkMidpoint = area == SqueezeArea::Lattice && GENERATE(false, true);
    const float radius = checkMidpoint ? 2.5f : 1.0f;
    SqueezeLattice cage;
    if (checkMidpoint) {
        cage.expansion = .4f;
        cage.falloff = 1.2f;
    }
    auto* lattice = checkMidpoint ? &cage : nullptr;
    if (!checkMidpoint)
        CheckPatchOptions(f, f.skirt, area);
    UndoStateProject ordinary;
    REQUIRE(f.ops.PrepareSqueeze({f.skirt}, {f.skirt}, options, radius, ordinary, area, nullptr, lattice).ok);
    REQUIRE(ordinary.usss.size() == 2);
    CHECK_FALSE(ordinary.usss[1].restDiffs.count(0));

    SqueezePatch plan;
    REQUIRE(f.ops.PrepareSqueeze({f.skirt}, {}, options, radius, state, area, &plan, lattice).ok);
    REQUIRE(state.usss.size() == 1);
    auto prepare = [&]() {
        return f.ops.PrepareSqueeze({f.skirt}, {f.skirt, f.skirt}, options, radius, state, area, &plan, lattice);
    };
    REQUIRE(prepare().ok);
    REQUIRE(state.usss.size() == 2);
    const auto expected = state.usss[1].restDiffs;
    REQUIRE_FALSE(expected.empty());
    CHECK_FALSE(expected.count(0));
    const auto inherited = state.usss[0].restDiffs;
    // Both the inherited skin samples and the follower now use the denser contact field.
    CHECK(inherited != ordinary.usss[0].restDiffs);
    CHECK(expected != ordinary.usss[1].restDiffs);
    REQUIRE(nif->GetShapes().size() == 2);
    CHECK_FALSE(f.ops.CreateSqueezePatch(state, plan, "Grow", {f.skirt}).ok);
    // Exercise the actual patch plan. Each retained triangle must split into four.
    std::vector<Triangle> sourceFaces;
    f.body->GetTriangles(sourceFaces);
    const auto keptFaces = std::count_if(sourceFaces.begin(), sourceFaces.end(), [&](const Triangle& t) {
        return plan.keep[t.p1] && plan.keep[t.p2] && plan.keep[t.p3];
    });
    REQUIRE(keptFaces > 0);
    const auto kept = static_cast<size_t>(std::count(plan.keep.begin(), plan.keep.end(), true));
    REQUIRE(f.ops.CreateSqueezePatch(state, plan, "Press", {f.skirt}).ok);
    auto check = [&]() {
        CHECK(f.project.GetBaseShape() == f.body);
        CHECK(*nif->GetVertsForShape(f.body) == body);
        CHECK(*nif->GetVertsForShape(f.skirt) == garment);
        CHECK_FALSE(f.project.GetDiffSet(f.project.activeSet["Press"], f.body));
        auto* follower = f.project.GetDiffSet(f.project.activeSet["Press"], f.skirt);
        REQUIRE(follower);
        REQUIRE(follower->size() == expected.size());
        for (const auto& [i, delta] : expected)
            CHECK(follower->at(i).DistanceTo(delta) < 1e-6f);
        auto patch = nif->FindBlockByName<NiShape>("Press Skin");
        REQUIRE(patch);
        REQUIRE(patch->GetNumVertices() > kept);
        REQUIRE(patch->GetNumTriangles() == 4 * keptFaces);
        auto* press = f.project.GetDiffSet(f.project.activeSet["Press"], patch);
        auto* grow = f.project.GetDiffSet(f.project.activeSet["Grow"], patch);
        REQUIRE(press);
        CHECK(std::any_of(press->begin(), press->end(), [&](const auto& entry) {
            return entry.first >= kept && !entry.second.IsZero(true);
        }));
        REQUIRE(grow);
        REQUIRE(grow->size() == patch->GetNumVertices());
        std::vector<Vector3> verts;
        std::vector<Triangle> tris;
        nif->GetVertsForShape(patch, verts);
        patch->GetTriangles(tris);
        auto border = MeshAnalysis::NearOpenEdges(verts, tris, 0, 1e-4f);
        auto uvs = nif->GetUvsForShape(patch);
        REQUIRE(uvs);
        REQUIRE(uvs->size() == verts.size());
        for (uint16_t i = 0; i < verts.size(); ++i) {
            if (i < kept) {
                const auto original = static_cast<size_t>(verts[i].y * 11 + verts[i].x);
                REQUIRE(original < bodyUVs.size());
                if (!border[i]) {
                    const auto& skin = inherited;
                    CHECK(press->count(i) == skin.count(original));
                    if (skin.count(original))
                        CHECK(press->at(i).DistanceTo(skin.at(original)) < 1e-6f);
                }
                CHECK((*uvs)[i].u == bodyUVs[original].u);
                CHECK((*uvs)[i].v == bodyUVs[original].v);
            }
            else {
                CHECK((*uvs)[i].u == Catch::Approx(verts[i].x / 10).margin(0.001f));
                CHECK((*uvs)[i].v == Catch::Approx(verts[i].y / 10).margin(0.001f));
            }
            CHECK(f.Weight(patch, "BoneRight", i) == Catch::Approx(verts[i].x / 10));
            CHECK(grow->at(i).z == 1.0f);
            if (border[i])
                CHECK_FALSE(press->count(i));
        }
    };
    check();
    f.ops.ApplySqueezePatch(state, true);
    CHECK_FALSE(f.project.ValidSlider("Press"));
    CHECK_FALSE(f.project.IsValidShape("Press Skin"));
    std::vector<Vector3> restored;
    f.project.GetMorphedVerts(f.skirt, restored);
    CHECK(restored == garment);
    f.ops.ApplySqueezePatch(state, false);
    check();

    auto file = folder.path / "SliderSets" / "Gloves.osp";
    REQUIRE(f.project.Save(wxFileName(wxString::FromUTF8(file.u8string())), "Gloves", "Gloves", "Gloves.nif", "meshes", "Gloves", false, false, false, false).empty());
    AnimSkeleton skeleton;
    MeshHost host;
    OutfitProject loaded(skeleton, &host, false);
    host.project = &loaded;
    REQUIRE(loaded.LoadFromSliderSet(file.u8string(), "Gloves") == 0);
    REQUIRE(loaded.ReloadReferenceShape() == 0);
    auto* patch = loaded.GetWorkNif()->FindBlockByName<NiShape>("Press Skin");
    REQUIRE(patch);
    CHECK(patch->GetNumVertices() > kept);
    CHECK(patch->GetNumTriangles() == 4 * keptFaces);
    CHECK_FALSE(loaded.IsValidShape("Body"));
    auto* skirt = loaded.GetWorkNif()->FindBlockByName<NiShape>("Skirt");
    REQUIRE(skirt);
    auto* savedFollower = loaded.GetDiffSet(loaded.activeSet["Press"], skirt);
    REQUIRE(savedFollower);
    REQUIRE(savedFollower->size() == expected.size());
    for (const auto& [i, delta] : expected)
        CHECK(savedFollower->at(i).DistanceTo(delta) < 1e-6f);
    std::vector<int> parts;
    REQUIRE(loaded.GetWorkNif()->GetShapePartitions(patch, slot, parts));
    REQUIRE(slot.size() == 1);
    CHECK(slot[0].partID == 34);
    CHECK(loaded.GetWorkAnim()->HasWeights("Press Skin", "BoneRight"));
    for (const auto& name : {"Grow", "Press"}) {
        auto* saved = loaded.GetDiffSet(loaded.activeSet[name], patch);
        REQUIRE(saved);
        auto* source = f.project.GetDiffSet(f.project.activeSet[name], nif->FindBlockByName<NiShape>("Press Skin"));
        REQUIRE(source);
        CHECK(*saved == *source);
    }

    if (checkMidpoint) {
        // The saved midpoint must follow the curved pressure profile even
        // though the idle vertex and the other sliders are linear.
        const Vector3 midpoint = (body[59] + body[60]) * .5f;
        const auto mid = std::find_if(plan.parents.begin(), plan.parents.end(), [](const auto& e) { return e.p1 == 59 && e.p2 == 60; });
        REQUIRE(mid != plan.parents.end());
        const auto delta = plan.deltas.at(mid - plan.parents.begin());
        const auto linear = (inherited.at(59) + inherited.at(60)) * .5f;
        REQUIRE(delta.DistanceTo(linear) > 1e-4f);
        const auto* verts = loaded.GetWorkNif()->GetVertsForShape(patch);
        REQUIRE(verts);
        const auto it = std::find_if(verts->begin() + kept, verts->end(), [&](const auto& v) {
            return v.x == midpoint.x && v.y == midpoint.y;
        });
        REQUIRE(it != verts->end());
        auto* saved = loaded.GetDiffSet(loaded.activeSet["Press"], patch);
        REQUIRE(saved);
        CHECK(saved->at(static_cast<uint16_t>(it - verts->begin())).DistanceTo(delta) < 1e-6f);
    }

    options.bulge = 0;
    REQUIRE(prepare().ok);
    CHECK(plan.pressure.at(60) < 0);
    CHECK(state.usss.at(0).restDiffs.count(60));
    const auto squeeze = state.usss[0].restDiffs;
    const auto follower = state.usss[1].restDiffs;
    const auto details = plan.deltas;
    options.affectBody = true;
    REQUIRE(prepare().ok);
    CHECK_FALSE(plan.bodyDiffs.empty());
    CHECK(state.usss[0].restDiffs == squeeze);
    CHECK(state.usss[1].restDiffs == follower);
    CHECK(plan.deltas == details);
}

TEST_CASE("Squeeze accepts a single unmasked face", "[OutfitProject][Squeeze]") {
    ProjectFixture f(.1f);
    auto* skirt = f.host.GetShapeMesh("Skirt");
    std::vector<float> mask(skirt->nVerts, 1);
    mask[24] = mask[25] = mask[31] = 0;
    REQUIRE(MaskOps::SetMask(*skirt, mask));
    MeshDeform::ContactMorphOptions options;
    options.bulge = options.smoothing = 0;
    for (auto area : {SqueezeArea::Surface, SqueezeArea::Lattice}) {
        UndoStateProject state;
        REQUIRE(f.ops.PrepareSqueeze({f.skirt}, {}, options, .7f, state, area).ok);
        CHECK(state.usss.front().restDiffs.count(60));
    }
}

TEST_CASE("A concave crop keeps the reference winding for pressure and body clearance", "[OutfitProject][Squeeze]") {
    ProjectFixture f(.1f);
    auto* nif = f.project.GetWorkNif();
    auto body = *nif->GetVertsForShape(f.body);
    for (auto& p : body) {
        const float x = p.x - 5, y = p.y - 5;
        p.z = (std::abs(x) == 5 || std::abs(y) == 5) ? -2.f : .01f * (x * x + y * y);
    }
    nif->SetVertsForShape(f.body, body);
    auto cover = *nif->GetVertsForShape(f.skirt);
    for (auto& p : cover) {
        p.x = 4 + .2f * p.x;
        p.y = 4 + .2f * p.y;
    }
    nif->SetVertsForShape(f.skirt, cover);
    f.AddBreastWeights();
    f.host.BuildMeshes();
    MeshDeform::ContactMorphOptions options;
    options.bulge = options.smoothing = options.tentDistance = 0;
    options.depth = .25f;
    options.depthWidth = .3f;
    options.contactDistance = .16f;
    options.affectBody = true;
    for (auto area : {SqueezeArea::Surface, SqueezeArea::Breasts, SqueezeArea::Lattice}) {
        SqueezePatch plan;
        UndoStateProject state;
        REQUIRE(f.ops.PrepareSqueeze({f.skirt}, {}, options, .51f, state, area, &plan).ok);
        const auto dz = state.usss.front().restDiffs.at(60).z;
        CHECK(dz < 0);
        CHECK(plan.pressure.at(60) < 0);
        CHECK(plan.bodyDiffs.at(60).z < dz);
    }
}

TEST_CASE("Patch trimming follows masked movement and preserves a stationary seam", "[OutfitProject][Squeeze]") {
    ProjectFixture f(.1f);
    auto* body = f.host.GetShapeMesh("Body");
    REQUIRE(body);
    std::vector<float> mask(body->nVerts);
    for (int i = 0; i < body->nVerts; ++i)
        if (i % 11 < 5)
            mask[i] = .98f;
    mask[62] = 1; // Locked inside the strong region.
    REQUIRE(MaskOps::SetMask(*body, mask));

    MeshDeform::ContactMorphOptions options;
    options.depth = .4f;
    options.bulge = 0;
    options.affectBody = true;
    SqueezePatch plan;
    UndoStateProject state;
    auto solve = [&]() {
        return f.ops.PrepareSqueeze({f.skirt}, {f.skirt}, options, 1.f, state, SqueezeArea::Surface, &plan);
    };
    REQUIRE(solve().ok);
    const auto full = plan.parents.size();
    REQUIRE(plan.keep.at(56));
    const float peak = plan.pressure.at(61);
    REQUIRE(peak < -.05f);
    options.patchCutoff = .05f;
    REQUIRE(solve().ok);
    CHECK(plan.parents.size() < full);
    CHECK_FALSE(plan.keep.at(56));
    CHECK_FALSE(plan.bodyDiffs.count(56));
    CHECK(plan.pressure.at(61) == peak);
    CHECK(plan.keep.at(62));
    CHECK_FALSE(plan.bodyDiffs.count(62));
    REQUIRE(plan.parents.size() == plan.deltas.size());
    REQUIRE(plan.parents.size() == plan.heat.size());
    REQUIRE(plan.parents.size() == plan.positions.size());
    std::vector<bool> used(plan.parents.size());
    for (const auto& t : plan.triangles)
        used.at(t.p1) = used.at(t.p2) = used.at(t.p3) = true;
    CHECK(std::all_of(used.begin(), used.end(), [](bool v) { return v; }));
    const auto border = MeshAnalysis::NearOpenEdges(plan.positions, plan.triangles, 0, options.weldDistance);
    for (size_t i = 0; i < plan.parents.size(); ++i) {
        const auto [a, b] = plan.parents[i];
        if (border[i] || (a == 62 && b == 62)) {
            CHECK(plan.deltas[i].IsZero());
            CHECK(plan.heat[i] == 0);
        }
    }

    REQUIRE(f.ops.CreateSqueezePatch(state, plan, "Trimmed", {f.skirt}).ok);
    auto* patch = f.project.GetWorkNif()->FindBlockByName<NiShape>("Trimmed Skin");
    REQUIRE(patch);
    CHECK(patch->GetNumVertices() == plan.parents.size());
    CHECK(patch->GetNumTriangles() == plan.triangles.size());
    f.ops.ApplySqueezePatch(state, true);
    options.patchCutoff = 10;
    CHECK_FALSE(solve().ok);
    CHECK(state.usss.empty());
}

TEST_CASE("A narrow strap can press between the original reference vertices", "[OutfitProject][Squeeze]") {
    ProjectFixture f(.1f);
    const auto area = GENERATE(SqueezeArea::Surface, SqueezeArea::Breasts, SqueezeArea::Unmasked, SqueezeArea::Lattice);
    if (area == SqueezeArea::Breasts)
        f.AddBreastWeights();
    auto* nif = f.project.GetWorkNif();
    auto strap = *nif->GetVertsForShape(f.skirt);
    for (auto& p : strap)
        p.x = 4.45f + .01f * p.x;
    nif->SetVertsForShape(f.skirt, strap);
    f.host.BuildMeshes();

    MeshDeform::ContactMorphOptions options;
    options.contactDistance = .16f;
    options.tentDistance = 0;
    options.depthWidth = .3f;
    options.depth = .25f;
    options.bulge = 0;
    options.smoothing = 0;
    options.patchCutoff = GENERATE(0.f, .05f);
    options.affectBody = true;
    UndoStateProject state;
    SqueezePatch plan;
    auto solve = [&](SqueezePatch* patch) {
        return f.ops.PrepareSqueeze({f.skirt}, {f.skirt}, options, .4f, state, area, patch);
    };
    CHECK_FALSE(solve(nullptr).ok);
    REQUIRE(solve(&plan).ok);
    REQUIRE(state.usss.size() == 2);
    CHECK(state.usss.front().restDiffs.empty());
    CHECK_FALSE(state.usss.back().restDiffs.empty());
    const auto mid = std::find_if(plan.parents.begin(), plan.parents.end(), [](const auto& e) { return e.p1 == 59 && e.p2 == 60; });
    REQUIRE(mid != plan.parents.end());
    CHECK(plan.heat.at(mid - plan.parents.begin()) < -.1f);
    CHECK(plan.bodyDiffs.count(59));
    CHECK(plan.bodyDiffs.count(60));
    std::vector<bool> previous(plan.keep.size(), false);
    CHECK_FALSE(plan.Overlaps(previous));
    previous[59] = true;
    CHECK(plan.Overlaps(previous));

    if (area == SqueezeArea::Lattice) {
        // The cage fits between the two coarse columns. Only the new midpoint is inside.
        SqueezeLattice cage;
        cage.expansion = .16f;
        cage.falloff = .1f;
        REQUIRE(f.ops.PrepareSqueeze({f.skirt}, {}, options, .4f, state, area, &plan, &cage).ok);
        CHECK(plan.Overlaps(previous));
    }

    // A second piece has ordinary contact on the coarse grid.
    auto* other = f.project.DuplicateShape(f.skirt, "Other");
    REQUIRE(other);
    for (auto& point : strap)
        point.x += 3.5f;
    nif->SetVertsForShape(other, strap);
    f.host.BuildMeshes();
    REQUIRE(f.ops.PrepareSqueeze({f.skirt, other}, {f.skirt, other}, options, .4f, state, area, &plan).ok);
    CHECK(plan.pressure.at(63) < -.1f);
    CHECK(plan.Overlaps(previous));
    const auto edge = std::find_if(plan.parents.begin(), plan.parents.end(), [](const auto& e) { return e.p1 == 59 && e.p2 == 60; });
    REQUIRE(edge != plan.parents.end());
    CHECK(plan.heat.at(edge - plan.parents.begin()) < -.1f);
}

TEST_CASE("Lattice keeps midpoint contact and clears the body between coarse columns", "[OutfitProject][Squeeze][lattice]") {
    ProjectFixture f(.1f);
    auto* nif = f.project.GetWorkNif();
    auto strap = *nif->GetVertsForShape(f.skirt);
    for (auto& p : strap)
        p.x = 4.45f + .01f * p.x;
    nif->SetVertsForShape(f.skirt, strap);
    f.host.BuildMeshes();

    const auto distance = GENERATE(.16f, .55f);
    const auto falloff = GENERATE(.1f, .5f);
    const bool locked = GENERATE(false, true);
    auto* mesh = f.host.GetShapeMesh("Body");
    if (locked) {
        std::vector<float> mask(mesh->nVerts);
        mask[59] = 1;
        REQUIRE(MaskOps::SetMask(*mesh, mask));
    }
    MeshDeform::ContactMorphOptions options;
    options.contactDistance = distance;
    options.tentDistance = options.bulge = options.smoothing = 0;
    options.depthWidth = .3f;
    options.depth = .25f;
    SqueezeLattice cage;
    cage.expansion = .16f;
    cage.falloff = falloff;
    UndoStateProject state;
    SqueezePatch plan;
    auto solve = [&]() {
        return f.ops.PrepareSqueeze({f.skirt}, {f.skirt}, options, .4f, state, SqueezeArea::Lattice, &plan, &cage);
    };
    REQUIRE(solve().ok);
    REQUIRE(plan.bodyDiffs.empty());
    REQUIRE(state.usss.size() == 2);
    const auto patch = plan.deltas;
    const auto outfit = state.usss.back().restDiffs;
    options.affectBody = true;
    REQUIRE(solve().ok);
    CHECK(plan.deltas == patch);
    CHECK(state.usss.back().restDiffs == outfit);
    const auto mid = std::find_if(plan.parents.begin(), plan.parents.end(), [](const auto& e) { return e.p1 == 59 && e.p2 == 60; });
    REQUIRE(mid != plan.parents.end());
    const size_t i = mid - plan.parents.begin();
    CHECK(plan.heat[i] < -.01f);
    CHECK(plan.bodyDiffs.count(59) == (locked ? 0 : 1));
    CHECK_FALSE(plan.bodyDiffs.count(58));
    REQUIRE(plan.bodyDiffs.count(60));
    const float body = .5f * (plan.bodyDiffs.at(60).z + (locked ? 0 : plan.bodyDiffs.at(59).z));
    const float gap = body - (plan.positions[i].z + plan.deltas[i].z);
    CHECK(gap >= options.bodyGap * (locked ? .5f : 1.f) - 1e-5f);
}

TEST_CASE("Several squeeze patches retain their own names, geometry and slider data", "[OutfitProject][Squeeze]") {
    ProjectFixture f(.1f);
    TempFolder folder;
    ProjectPathScope paths(folder.path);
    auto* nif = f.project.GetWorkNif();
    auto* shader = nif->GetShader(f.body);
    REQUIRE(shader);
    shader->SetShaderType(nifly::BSLSP_SKINTINT);
    std::string diffuse = "textures\\body.dds", normal = "textures\\body_msn.dds";
    nif->SetTextureSlot(f.body, diffuse, 0);
    nif->SetTextureSlot(f.body, normal, 1);
    f.project.SetTextures(f.body, {"preview.dds", "preview_msn.dds"});
    auto* second = f.project.DuplicateShape(f.skirt, "Band");
    REQUIRE(second);
    std::vector<Vector3> verts;
    for (auto* garment : {f.skirt, second}) {
        nif->GetVertsForShape(garment, verts);
        for (auto& p : verts)
            p.x = (garment == second ? 6.f : 2.f) + .2f * p.x;
        nif->SetVertsForShape(garment, verts);
    }
    f.host.BuildMeshes();

    auto create = [&](NiShape* garment, const std::string& name, UndoStateProject& state) {
        SqueezePatch plan;
        MeshDeform::ContactMorphOptions options;
        options.bulgeWidth = .7f;
        REQUIRE(f.ops.PrepareSqueeze({garment}, {garment}, options, 1.f, state, SqueezeArea::Lattice, &plan).ok);
        if (garment == second)
            CHECK_FALSE(f.ops.CreateSqueezePatch(state, plan, "Squeeze", {garment}).ok);
        REQUIRE(f.ops.CreateSqueezePatch(state, plan, name, {garment}).ok);
        auto* skin = nif->FindBlockByName<NiShape>(name + " Skin");
        REQUIRE(skin);
        std::vector<Vector3> active;
        f.project.GetMorphedVerts(skin, active);
        REQUIRE(active.size() == plan.positions.size());
        for (size_t i = 0; i < active.size(); ++i)
            CHECK(active[i].DistanceTo(plan.positions[i] + plan.deltas[i]) < 1e-5f);
        f.host.BuildMeshes();
    };
    UndoStateProject first, last;
    create(f.skirt, "Squeeze", first);
    auto* skin = nif->FindBlockByName<NiShape>("Squeeze Skin");
    const auto firstData = *f.project.GetDiffSet(f.project.activeSet["Squeeze"], skin);
    create(second, "Squeeze 2", last);
    f.ops.ApplySqueezePatch(last, true);
    CHECK_FALSE(f.project.IsValidShape("Squeeze 2 Skin"));
    REQUIRE(f.project.IsValidShape("Squeeze Skin"));
    REQUIRE(f.project.ValidSlider("Squeeze"));
    f.ops.ApplySqueezePatch(last, false);

    auto verify = [&](OutfitProject& project) {
        for (const std::string name : {"Squeeze", "Squeeze 2"}) {
            auto* patch = project.GetWorkNif()->FindBlockByName<NiShape>(name + " Skin");
            REQUIRE(patch);
            auto* material = project.GetWorkNif()->GetShader(patch);
            REQUIRE(material);
            CHECK(material->IsSkinTinted());
            std::string texture;
            project.GetWorkNif()->GetTextureSlot(patch, texture, 0);
            CHECK(texture == diffuse);
            project.GetWorkNif()->GetTextureSlot(patch, texture, 1);
            CHECK(texture == normal);
            if (&project == &f.project)
                CHECK(project.GetShapeTextures(patch) == project.GetShapeTextures(f.body));
            REQUIRE(project.ValidSlider(name));
            auto* own = project.GetDiffSet(project.activeSet[name], patch);
            REQUIRE(own);
            CHECK_FALSE(own->empty());
            if (name == "Squeeze")
                CHECK(*own == firstData);
            auto* other = project.GetDiffSet(project.activeSet[name == "Squeeze" ? "Squeeze 2" : "Squeeze"], patch);
            CHECK((!other || other->empty()));
        }
    };
    verify(f.project);
    auto file = folder.path / "SliderSets" / "Bands.osp";
    REQUIRE(f.project.Save(wxFileName(wxString::FromUTF8(file.u8string())), "Bands", "Bands", "Bands.nif", "meshes", "Bands", false, false, false, false).empty());
    AnimSkeleton skeleton;
    MeshHost host;
    OutfitProject loaded(skeleton, &host, false);
    host.project = &loaded;
    REQUIRE(loaded.LoadFromSliderSet(file.u8string(), "Bands") == 0);
    REQUIRE(loaded.ReloadReferenceShape() == 0);
    verify(loaded);
}

TEST_CASE("A coarse reference recedes under a subdivided squeeze patch only where needed", "[OutfitProject][Squeeze]") {
    ProjectFixture f(.1f);
    auto* nif = f.project.GetWorkNif();
    std::vector<Vector3> garment, body;
    nif->GetVertsForShape(f.skirt, garment);
    nif->GetVertsForShape(f.body, body);
    for (auto& p : garment)
        p.x = 4 + .2f * p.x;
    nif->SetVertsForShape(f.skirt, garment);
    f.host.BuildMeshes();

    UndoStateProject state;
    SqueezePatch patch;
    SqueezeLattice cage;
    cage.expansion = .5f;
    cage.falloff = 2.f;
    MeshDeform::ContactMorphOptions options;
    auto solve = [&]() {
        return f.ops.PrepareSqueeze({f.skirt}, {f.skirt}, options, 2.5f, state, SqueezeArea::Lattice, &patch, &cage);
    };
    REQUIRE(solve().ok);
    CHECK(patch.bodyDiffs.empty());
    const auto skin = state.usss.front().restDiffs;
    options.affectBody = true;
    REQUIRE(solve().ok);
    CHECK(state.usss.front().restDiffs == skin);
    std::vector<Triangle> tris;
    f.body->GetTriangles(tris);
    const auto normal = ClippingFixer::OutwardVertexNormals(body, tris).at(60);
    const auto first = patch.bodyDiffs.at(60);
    options.bodyGap += .1f;
    REQUIRE(solve().ok);
    CHECK((patch.bodyDiffs.at(60) - first).dot(normal) == Catch::Approx(-.1f));
    for (const auto& entry : patch.bodyDiffs)
        CHECK(entry.second.dot(normal) < 0);
    const auto mid = std::find_if(patch.parents.begin(), patch.parents.end(), [](const auto& e) { return e.p1 == 59 && e.p2 == 60; });
    REQUIRE(mid != patch.parents.end());
    const float midpoint = patch.deltas.at(mid - patch.parents.begin()).dot(normal) - .01f;
    CHECK((patch.bodyDiffs.at(59) + patch.bodyDiffs.at(60)).dot(normal) * .5f <= midpoint - options.bodyGap + 1e-5f);

    REQUIRE(f.ops.CreateSqueezePatch(state, patch, "Press", {f.skirt}).ok);
    std::vector<Vector3> moved, restored;
    f.project.GetMorphedVerts(f.body, moved);
    CHECK(moved[60].z == Catch::Approx(patch.bodyDiffs.at(60).z));
    CHECK(moved.front() == body.front());
    f.ops.ApplySqueezePatch(state, true);
    f.project.GetMorphedVerts(f.body, restored);
    CHECK(restored == body);
    f.ops.ApplySqueezePatch(state, false);
    f.project.GetMorphedVerts(f.body, restored);
    CHECK(restored == moved);
}

TEST_CASE("Breast squeeze requires reference weights and respects the edit mask", "[OutfitProject][Squeeze]") {
    ProjectFixture f(0.2f);
    UndoStateProject state;
    auto prepare = [&]() {
        return f.ops.PrepareSqueeze({f.skirt}, {f.skirt}, {}, 2.5f, state, SqueezeArea::Breasts).ok;
    };
    CHECK_FALSE(prepare());
    CHECK(state.usss.empty());

    f.AddBreastWeights();
    Mesh* mesh = f.host.GetShapeMesh("Body");
    REQUIRE(mesh);
    std::vector<float> mask(mesh->nVerts, 0.0f);
    mask[60] = 1.0f;
    REQUIRE(MaskOps::SetMask(*mesh, mask));
    REQUIRE(prepare());
    REQUIRE(state.usss.size() == 2);
    CHECK_FALSE(state.usss.front().restDiffs.count(60));
    CHECK(state.usss.front().restDiffs.count(61));
    MeshDeform::ContactMorphOptions options;
    SqueezePatch plan;
    auto patch = [&]() {
        return f.ops.PrepareSqueeze({f.skirt}, {f.skirt}, options, 2.5f, state, SqueezeArea::Breasts, &plan);
    };
    REQUIRE(patch().ok);
    REQUIRE(state.usss.size() == 2);
    const auto skin = state.usss.front().restDiffs;
    const auto outfit = state.usss.back().restDiffs;
    const auto detail = plan.deltas;
    CheckPatchOptions(f, f.skirt, SqueezeArea::Breasts);
    CHECK(plan.pressure.at(61) < 0);
    options.affectBody = true;
    REQUIRE(patch().ok);
    CHECK_FALSE(plan.bodyDiffs.count(60));
    CHECK(plan.bodyDiffs.count(61));
    CHECK(plan.deltas == detail);
    CHECK(state.usss.front().restDiffs == skin);
    CHECK(state.usss.back().restDiffs == outfit);
    mesh->MaskFill(1.0f);
    CHECK_FALSE(prepare());
    CHECK(state.usss.empty());
}

TEST_CASE("Squeeze lattice clips both the reference and followers after smoothing", "[OutfitProject][Squeeze][lattice]") {
    ProjectFixture f(0.2f);
    SqueezeLattice cage;
    UndoStateProject state;
    auto preview = [&]() {
        return f.ops.PrepareSqueeze({f.skirt}, {f.skirt}, {}, 2.5f, state, SqueezeArea::Lattice, nullptr, &cage);
    };
    cage.expansion = 0;
    cage.falloff = 1;
    cage.scale.x = 2.0f / 10.5f;
    cage.scale.z = 100;
    cage.offset.x = 1;
    REQUIRE(preview().ok);
    REQUIRE(state.usss.size() == 2);
    CHECK(cage.grid.center.x == Catch::Approx(6));
    CHECK(cage.grid.dimensions.x == Catch::Approx(2));
    CHECK(state.usss[0].restDiffs.count(61)); // x=6
    CHECK_FALSE(state.usss[0].restDiffs.count(58)); // x=3
    CHECK_FALSE(state.usss[1].restDiffs.count(22));
    CHECK(state.usss[1].restDiffs.count(24));

    {
        SqueezePatch plan;
        MeshDeform::ContactMorphOptions options;
        options.compensatePatch = true;
        options.extraLift = .15f;
        cage.offset.x = 1.95f;
        REQUIRE(f.ops.PrepareSqueeze({f.skirt}, {f.skirt}, options, 2.5f, state, SqueezeArea::Lattice, &plan, &cage).ok);
        REQUIRE(state.usss.size() == 2);
        REQUIRE(plan.pressure.at(60) < 0);
        CHECK(std::abs(state.usss[0].restDiffs.at(60).z) < .005f);
        CHECK(std::abs(state.usss[1].restDiffs.at(24).z) < .005f);
        cage.offset.x = 1;
    }

    cage.degrees.z = 90;
    REQUIRE(preview().ok);
    CHECK(state.usss[0].restDiffs.count(58));
    CHECK_FALSE(state.usss[0].restDiffs.count(28));
    CHECK(state.usss[1].restDiffs.count(22));
    cage.offset.x = 50;
    CHECK_FALSE(preview().ok);
    CHECK(state.usss.empty());
    CHECK(cage.grid.center.x == Catch::Approx(55)); // Misplaced cage can still be drawn
    cage.falloff = 0;
    CHECK_FALSE(preview().ok);
    CHECK(cage.grid.dimensions.x == 0);
}

TEST_CASE("Lattice fits the unmasked pressing surface and mirrors at world X zero", "[OutfitProject][Squeeze][lattice]") {
    ProjectFixture f(.2f);
    nifly::MatTransform toWorld;
    toWorld.translation.x = -5;
    for (auto* shape : {f.body, f.skirt})
        f.project.GetWorkAnim()->SetTransformShapeToGlobal(shape, toWorld);

    auto* skirt = f.host.GetShapeMesh("Skirt");
    REQUIRE(skirt);
    std::vector<float> mask(skirt->nVerts);
    for (int i = 0; i < skirt->nVerts; i++)
        mask[i] = i % 7 >= 2 && i % 7 <= 4 ? 1.f : 0.f; // Two bands in a single shape.
    REQUIRE(MaskOps::SetMask(*skirt, mask));

    SqueezeLattice cage;
    cage.falloff = .5f;
    UndoStateProject state;
    auto preview = [&]() {
        return f.ops.PrepareSqueeze({f.skirt}, {f.skirt}, {}, 1.f, state, SqueezeArea::Lattice, nullptr, &cage);
    };
    REQUIRE(preview().ok);
    CHECK(cage.grid.center.x == Catch::Approx(5));
    cage.mirrorX = true;
    REQUIRE(preview().ok);
    REQUIRE(state.usss.size() == 2);
    CHECK(cage.grid.center.x == Catch::Approx(9.16667f).margin(.001));
    CHECK(cage.Reflect(cage.grid.center).x == Catch::Approx(.83333f).margin(.001));
    CHECK(cage.Influence({5, 5, 0}) == 0);
    CHECK_FALSE(state.usss[0].restDiffs.count(60));
    CHECK(state.usss[0].restDiffs.count(56));
    CHECK(state.usss[0].restDiffs.count(64));
    CHECK(state.usss[1].restDiffs.count(22));
    CHECK(state.usss[1].restDiffs.count(26));
    CHECK_FALSE(state.usss[1].restDiffs.count(24));

    // Mirroring the cage must not copy pressure onto a masked side.
    for (int i = 0; i < skirt->nVerts; i++)
        if (i % 7 < 2)
            mask[i] = 1;
    REQUIRE(MaskOps::SetMask(*skirt, mask));
    REQUIRE(preview().ok);
    REQUIRE(state.usss.size() == 2);
    CHECK_FALSE(state.usss[0].restDiffs.count(56));
    CHECK(state.usss[0].restDiffs.count(64));
    CHECK_FALSE(state.usss[1].restDiffs.count(22));
    cage.mirrorX = false;
    REQUIRE(preview().ok);
    CHECK(cage.grid.center.x == Catch::Approx(9.16667f).margin(.001));

    cage.mirrorX = true;
    cage.degrees.z = 30;
    cage.offset.x = -.5f;
    REQUIRE(preview().ok);
    const auto p = cage.grid.center + cage.grid.rotation * Vector3(cage.grid.dimensions.x * .5f + .25f, 1, 0);
    CHECK(cage.Influence(p) == Catch::Approx(.5f).margin(.0001));
    CHECK(cage.Influence(cage.Reflect(p)) == Catch::Approx(.5f).margin(.0001));
    cage.expansion = 10;
    REQUIRE(preview().ok);
    CHECK(cage.Influence({5, 5, 0}) == 1); // Overlapping boxes never add pressure twice.
    skirt->MaskFill(1);
    CHECK_FALSE(preview().ok);
    CHECK(state.usss.empty());
    CHECK(cage.grid.dimensions.x == 0);
}

TEST_CASE("World X mirror stays fixed when the reference rotates, scales and moves", "[OutfitProject][Squeeze][lattice]") {
    ProjectFixture f(.2f);
    nifly::MatTransform toWorld;
    toWorld.rotation = nifly::RotVecToMat({0, 0, 1.57079633f});
    toWorld.translation = {10, 3, 7};
    toWorld.scale = 2;
    for (auto* shape : {f.body, f.skirt})
        f.project.GetWorkAnim()->SetTransformShapeToGlobal(shape, toWorld);

    SqueezeLattice cage;
    cage.mirrorX = true;
    cage.degrees.z = 21;
    cage.offset.x = .45f;
    UndoStateProject state;
    REQUIRE(f.ops.PrepareSqueeze({f.skirt}, {f.skirt}, {}, 1.f, state, SqueezeArea::Lattice, nullptr, &cage).ok);
    const auto p = cage.grid.center + cage.grid.rotation * Vector3(1, .4f, 0);
    auto world = toWorld.ApplyTransform(p);
    auto other = toWorld.ApplyTransform(cage.Reflect(p));
    CHECK(std::abs(world.x) > 1);
    world.x = -world.x;
    CHECK(world.DistanceTo(other) < .0001f);
}

TEST_CASE("A bracelet squeezes only the limb it surrounds, with room for a bulge", "[OutfitProject][Squeeze][lattice]") {
    ProjectFixture f;
    auto* nif = f.project.GetWorkNif();
    std::vector<Vector3> vertices;
    std::vector<Triangle> triangles;
    auto tube = [&](float center, float radius, int halfRows) {
        for (int row = -halfRows; row <= halfRows; row++) {
            const int start = static_cast<int>(vertices.size());
            for (int i = 0; i < 32; i++) {
                const float a = i * 6.2831853f / 32;
                vertices.emplace_back(center + radius * std::cos(a), radius * std::sin(a), row * .5f);
                if (row == -halfRows)
                    continue;
                int u = start + i, v = start + (i + 1) % 32;
                triangles.emplace_back(u - 32, v - 32, u);
                triangles.emplace_back(u, v - 32, v);
            }
        }
    };
    tube(0, 3, 12);
    const auto second = vertices.size();
    tube(6.4f, 3, 12); // The other limb is also within contact distance of the band.
    auto* limbs = nif->CreateShapeFromData("Limbs", &vertices, &triangles, nullptr);
    f.project.SetBaseShape(limbs, false);
    vertices.clear();
    triangles.clear();
    tube(0, 3.15f, 2);
    auto* band = nif->CreateShapeFromData("Band", &vertices, &triangles, nullptr);
    f.host.BuildMeshes();

    SECTION("Midpoint contact on the other limb cannot seed the patch") {
        // A thin band between rows touches the first limb at its vertices,
        // but reaches the second only at the midpoints of vertical edges.
        for (auto& v : vertices)
            v.z = .25f + .025f * v.z;
        nif->SetVertsForShape(band, vertices);
        f.host.BuildMeshes();
        MeshDeform::ContactMorphOptions options;
        options.contactDistance = .28f;
        options.tentDistance = options.bulge = options.smoothing = 0;
        options.depth = .2f;
        UndoStateProject state;
        SqueezePatch patch;
        REQUIRE(f.ops.PrepareSqueeze({band}, {}, options, .6f, state, SqueezeArea::Lattice, &patch).ok);
        CHECK(patch.keep.at(12 * 32));
        CHECK(std::none_of(patch.keep.begin() + second, patch.keep.end(), [](bool keep) { return keep; }));
        return;
    }

    SECTION("Automatic cuffs evaluate the same rim on the subdivided patch") {
        f.project.CreateSkinning(limbs);
        std::unordered_map<uint16_t, float> upper, lower;
        for (uint16_t i = 0; i < second; ++i)
            (i < 4 * 32 ? lower : upper)[i] = 1.f;
        f.project.AddCustomBoneRef("L Thigh", "", nifly::MatTransform());
        f.project.AddCustomBoneRef("L Calf", "", nifly::MatTransform());
        f.project.GetWorkAnim()->SetWeights("Limbs", "L Thigh", upper);
        f.project.GetWorkAnim()->SetWeights("Limbs", "L Calf", lower);
        CheckPatchOptions(f, band, SqueezeArea::Cuffs);
        auto* mesh = f.host.GetShapeMesh("Band");
        for (bool usePatch : {false, true}) {
            SqueezePatch plan;
            UndoStateProject edit;
            auto depth = [&](float mask) {
                mesh->MaskFill(mask);
                REQUIRE(f.ops.PrepareSqueeze({band}, {}, {}, 1.5f, edit, SqueezeArea::Cuffs, usePatch ? &plan : nullptr).ok);
                return edit.usss.front().restDiffs.at(12 * 32).x;
            };
            const float full = depth(0);
            CHECK(depth(.5f) == Catch::Approx(.5f * full));
        }
        std::vector<float> mask(vertices.size());
        for (size_t i = 0; i < mask.size(); ++i)
            mask[i] = vertices[i].x > 1.f ? 1.f : 0.f;
        REQUIRE(MaskOps::SetMask(*mesh, mask));
        for (bool usePatch : {false, true}) {
            SqueezePatch plan;
            UndoStateProject edit;
            REQUIRE(f.ops.PrepareSqueeze({band}, {band}, {}, 1.5f, edit, SqueezeArea::Cuffs, usePatch ? &plan : nullptr).ok);
            REQUIRE(edit.usss.size() == 2);
            CHECK_FALSE(edit.usss.front().restDiffs.count(12 * 32));
            CHECK(edit.usss.front().restDiffs.count(12 * 32 + 16));
            CHECK_FALSE(edit.usss.back().restDiffs.count(2 * 32));
        }
        mesh->MaskFill(0);
    }

    SqueezeLattice cage;
    SqueezePatch patch;
    UndoStateProject state;
    MeshDeform::ContactMorphOptions options;
    options.depth = .5f;
    options.depthWidth = .6f;
    auto preview = [&](SqueezePatch* plan) {
        return f.ops.PrepareSqueeze({band}, {band}, options, 1.5f, state, SqueezeArea::Lattice, plan, &cage);
    };
    REQUIRE(preview(nullptr).ok);
    REQUIRE(state.usss.size() == 2);
    const auto skin = state.usss.front().restDiffs;
    CHECK(skin.at(12 * 32).x < 0);
    CHECK(skin.at(17 * 32).x > 0);
    CHECK(skin.at(7 * 32).x > 0);
    for (const auto& diff : skin)
        CHECK(static_cast<size_t>(diff.first) < second);
    const auto outfit = state.usss.back().restDiffs;
    REQUIRE(preview(&patch).ok);
    REQUIRE(patch.pressure.size() == limbs->GetNumVertices());
    REQUIRE(state.usss.size() == 2);
    const auto fine = state.usss.front().restDiffs;
    const auto follower = state.usss.back().restDiffs;
    const float inward = fine.at(12 * 32).x;
    const float outward = fine.at(17 * 32).x;
    CHECK(inward < 0);
    CHECK(outward > 0);
    CHECK(patch.pressure[12 * 32] == Catch::Approx(inward).margin(.001));
    CHECK(patch.pressure[17 * 32] == Catch::Approx(outward).margin(.001));
    CHECK(patch.keep.at(12 * 32));
    CHECK(follower.at(2 * 32).x < 0);
    CHECK(std::none_of(patch.keep.begin() + second, patch.keep.end(), [](bool keep) { return keep; }));

    // Scaling one shoulder of the bracelet leaves the opposite shoulder and groove intact.
    options.upperBulge = .6f;
    REQUIRE(preview(&patch).ok);
    CHECK(patch.pressure[17 * 32] == Catch::Approx(.6f * outward).margin(.001));
    CHECK(patch.pressure[7 * 32] == Catch::Approx(fine.at(7 * 32).x).margin(.001));
    CHECK(state.usss.front().restDiffs.at(12 * 32) == fine.at(12 * 32));
    options.upperBulge = 1;
    options.lowerBulge = 0;
    REQUIRE(preview(nullptr).ok);
    CHECK_FALSE(state.usss.front().restDiffs.count(7 * 32));
    CHECK(state.usss.front().restDiffs.at(17 * 32) == skin.at(17 * 32));
    CHECK(state.usss.front().restDiffs.at(12 * 32) == skin.at(12 * 32));
    options.lowerBulge = 1;

    options.compensatePatch = true;
    REQUIRE(preview(nullptr).ok);
    CHECK(state.usss.at(0).restDiffs == skin);
    CHECK(state.usss.at(1).restDiffs == outfit);
    REQUIRE(preview(&patch).ok);
    REQUIRE(state.usss.size() == 2);
    const auto& lifted = state.usss.front().restDiffs;
    const float bottom = lifted.at(12 * 32).x;
    const float rise = bottom - inward;
    CHECK(bottom > .01f); // Clear the idle patch inset.
    CHECK(lifted.at(17 * 32).x - bottom == Catch::Approx(outward - inward).margin(.01));
    CHECK(state.usss.back().restDiffs.at(2 * 32).x - follower.at(2 * 32).x == Catch::Approx(rise).margin(.01));
    CHECK(patch.pressure.at(12 * 32) == Catch::Approx(inward).margin(.001));
    CHECK(std::none_of(patch.keep.begin() + second, patch.keep.end(), [](bool keep) { return keep; }));

    options.extraLift = .15f;
    REQUIRE(preview(&patch).ok);
    CHECK(state.usss.front().restDiffs.at(12 * 32).x == Catch::Approx(bottom + .15f).margin(.001));
    // Measure on the outer side, away from the second limb's clearance constraint.
    const auto outer = 2 * 32 + 16;
    CHECK(follower.at(outer).x - state.usss.back().restDiffs.at(outer).x == Catch::Approx(rise + .15f).margin(.01));
    options.affectBody = true;
    REQUIRE(preview(&patch).ok);
    CHECK_FALSE(patch.bodyDiffs.count(12 * 32));
    CHECK_FALSE(patch.bodyDiffs.count(17 * 32));
    options.affectBody = false;
    options.extraLift = 0;

    auto* mesh = f.host.GetShapeMesh("Limbs");
    REQUIRE(mesh);
    std::vector<float> mask(mesh->nVerts);
    mask[12 * 32] = .5f;
    mask[17 * 32] = 1;
    REQUIRE(MaskOps::SetMask(*mesh, mask));
    REQUIRE(preview(&patch).ok);
    CHECK_FALSE(state.usss.at(0).restDiffs.count(17 * 32));
    CHECK(state.usss.at(0).restDiffs.at(12 * 32).x == Catch::Approx(.5f * bottom).margin(.001));
    options.compensatePatch = false;
    REQUIRE(preview(&patch).ok);
    CHECK(patch.pressure.at(12 * 32) == Catch::Approx(.5f * inward).margin(.001));
    CHECK(patch.pressure.at(17 * 32) == 0);
    CHECK(state.usss.at(0).restDiffs.at(12 * 32).x == Catch::Approx(.5f * inward));
    CHECK_FALSE(state.usss.at(0).restDiffs.count(17 * 32));
    mesh->MaskFill(0);
    cage.expansion = 0;
    cage.falloff = .75f;
    REQUIRE(preview(nullptr).ok);
    CHECK_FALSE(state.usss.front().restDiffs.count(17 * 32));
}

TEST_CASE("Squeeze pressure can come from the border or a painted area", "[OutfitProject][Squeeze]") {
    ProjectFixture f(0.2f);
    MeshDeform::ContactMorphOptions options;
    options.depthWidth = 0.5f;
    options.bulge = 0.0f;
    options.smoothing = 0;
    UndoStateProject state;
    auto prepare = [&](SqueezeArea area) {
        return f.ops.PrepareSqueeze({f.skirt}, {}, options, 0.5f, state, area).ok;
    };

    REQUIRE(prepare(SqueezeArea::Surface));
    CHECK(state.usss.at(0).restDiffs.count(60));
    REQUIRE(prepare(SqueezeArea::OpenEdges));
    CHECK(state.usss.at(0).restDiffs.count(0));
    CHECK_FALSE(state.usss.at(0).restDiffs.count(60));

    REQUIRE(prepare(SqueezeArea::Unmasked));
    CHECK(state.usss.at(0).restDiffs.count(60));
    Mesh* skirt = f.host.GetShapeMesh("Skirt");
    REQUIRE(skirt);
    std::vector<float> mask(skirt->nVerts, 1.0f);
    mask.at(24) = 0.0f; // Center of the coarser grid
    REQUIRE(MaskOps::SetMask(*skirt, mask));
    REQUIRE(prepare(SqueezeArea::Unmasked));
    CHECK_FALSE(state.usss.at(0).restDiffs.count(0));
    CHECK(state.usss.at(0).restDiffs.count(60));
    skirt->MaskFill(1.0f);
    CHECK_FALSE(prepare(SqueezeArea::Unmasked));
    CHECK(state.usss.empty());
}

TEST_CASE("A single masked pressure vertex stays locked through smoothing", "[OutfitProject][Squeeze]") {
    const auto area = GENERATE(SqueezeArea::Surface, SqueezeArea::OpenEdges, SqueezeArea::Unmasked, SqueezeArea::Lattice, SqueezeArea::Breasts);
    const bool patch = GENERATE(false, true);
    ProjectFixture f(.1f);
    if (area == SqueezeArea::Breasts)
        f.AddBreastWeights();
    MeshDeform::ContactMorphOptions options;
    options.depth = .3f;
    options.depthWidth = 2.5f;
    options.affectBody = true;
    UndoStateProject state;
    SqueezePatch plan;
    auto solve = [&]() {
        auto result = f.ops.PrepareSqueeze({f.skirt}, {f.skirt}, options, 2.5f, state, area, patch ? &plan : nullptr);
        INFO(result.error);
        REQUIRE(result.ok);
        REQUIRE(state.usss.size() == 2);
    };
    solve();
    REQUIRE(state.usss.front().restDiffs.count(60));
    REQUIRE(state.usss.back().restDiffs.count(24));
    const auto bodyDelta = state.usss.front().restDiffs.at(60);
    const auto clothDelta = state.usss.back().restDiffs.at(24);
    auto* other = f.project.DuplicateShape(f.skirt, "Other");
    REQUIRE(other);
    f.host.BuildMeshes();
    auto* mesh = f.host.GetShapeMesh("Skirt");
    REQUIRE(mesh);
    mesh->MaskFill(.5f);
    solve();
    CHECK(state.usss.front().restDiffs.at(60).DistanceTo(bodyDelta * .5f) < .0001f);
    CHECK(state.usss.back().restDiffs.at(24).DistanceTo(clothDelta * .5f) < .0001f);
    // The same garment as a separate, unmasked follower inherits the pressure once.
    REQUIRE(f.ops.PrepareSqueeze({f.skirt}, {other}, options, 2.5f, state, area, patch ? &plan : nullptr).ok);
    REQUIRE(state.usss.size() == 2);
    CHECK(state.usss.back().restDiffs.at(24).DistanceTo(clothDelta * .5f) < .0001f);
    std::vector<float> mask(mesh->nVerts);
    mask[24] = 1; // Directly above reference vertex 60.
    REQUIRE(MaskOps::SetMask(*mesh, mask));
    solve();
    CHECK_FALSE(state.usss.back().restDiffs.count(24));
    CHECK_FALSE(state.usss.front().restDiffs.count(60));
    CHECK_FALSE(plan.bodyDiffs.count(60));
    if (patch)
        CHECK(plan.pressure.at(60) == 0);

    // An overlapping piece is free to press at the same point.
    REQUIRE(f.ops.PrepareSqueeze({f.skirt, other}, {f.skirt}, options, 2.5f, state, area, patch ? &plan : nullptr).ok);
    REQUIRE(state.usss.size() == 2);
    CHECK(state.usss.front().restDiffs.count(60));
    CHECK_FALSE(state.usss.back().restDiffs.count(24));
}

TEST_CASE("Squeeze honors the strongest reference mask across a UV seam", "[OutfitProject][Squeeze]") {
    const bool patch = GENERATE(false, true);
    const float weight = GENERATE(.5f, 1.f);
    ProjectFixture f(.1f);
    auto* nif = f.project.GetWorkNif();
    auto verts = *nif->GetVertsForShape(f.body);
    std::vector<Triangle> tris;
    f.body->GetTriangles(tris);
    // Split the middle column of the 11 x 11 reference grid.
    verts.reserve(132);
    for (int i = 5; i < 121; i += 11)
        verts.push_back(verts[i]);
    for (auto& t : tris) {
        if (t.p1 % 11 <= 5 && t.p2 % 11 <= 5 && t.p3 % 11 <= 5)
            continue;
        for (auto* v : {&t.p1, &t.p2, &t.p3})
            if (*v % 11 == 5)
                *v = static_cast<uint16_t>(121 + *v / 11);
    }
    auto* reference = nif->CreateShapeFromData("Split", &verts, &tris, nullptr);
    REQUIRE(reference);
    f.project.SetBaseShape(reference, false);
    f.host.BuildMeshes();
    auto* mesh = f.host.GetShapeMesh("Split");
    REQUIRE(mesh);
    std::vector<float> mask(verts.size());
    mask[60] = weight; // Vertex 126 is its unmasked copy.
    REQUIRE(MaskOps::SetMask(*mesh, mask));

    MeshDeform::ContactMorphOptions options;
    options.depth = .3f;
    options.compensatePatch = patch;
    UndoStateProject state;
    SqueezePatch plan;
    auto result = f.ops.PrepareSqueeze({f.skirt}, {}, options, 1.5f, state, SqueezeArea::Unmasked, patch ? &plan : nullptr);
    INFO(result.error);
    REQUIRE(result.ok);
    REQUIRE_FALSE(state.usss.empty());
    const auto& diff = state.usss.front().restDiffs;
    REQUIRE(diff.count(60) == (weight < 1.f));
    REQUIRE(diff.count(126) == diff.count(60));
    if (weight < 1.f)
        CHECK(diff.at(60).DistanceTo(diff.at(126)) < .00001f);
    CHECK(mesh->mask[126] == 0);
}

TEST_CASE("A masked decoration cannot block pressure from the strap in the same shape", "[OutfitProject][Squeeze]") {
    const bool patch = GENERATE(false, true);
    const auto area = GENERATE(SqueezeArea::Surface, SqueezeArea::Unmasked, SqueezeArea::Lattice);
    ProjectFixture f(.1f);
    auto* nif = f.project.GetWorkNif();
    auto verts = *nif->GetVertsForShape(f.skirt);
    std::vector<Triangle> tris;
    f.skirt->GetTriangles(tris);
    // A disconnected knot is closer to the reference than the pressing cloth.
    verts.insert(verts.end(), {{4, 4, .05f}, {6, 4, .05f}, {5, 6, .05f}});
    tris.emplace_back(49, 50, 51);
    auto* shape = nif->CreateShapeFromData("Strap", &verts, &tris, nullptr);
    REQUIRE(shape);
    f.host.BuildMeshes();
    std::vector<float> mask(verts.size());
    mask[49] = mask[50] = mask[51] = 1;
    mask[8] = 1; // A lock on the actual pressing island must still work.
    REQUIRE(MaskOps::SetMask(*f.host.GetShapeMesh("Strap"), mask));

    MeshDeform::ContactMorphOptions options;
    options.depth = .3f;
    UndoStateProject state;
    SqueezePatch plan;
    auto solve = [&]() {
        return f.ops.PrepareSqueeze({shape}, {shape}, options, 2.5f, state, area, patch ? &plan : nullptr, nullptr, {shape});
    };
    REQUIRE(solve().ok);
    REQUIRE(state.usss.size() == 2);
    CHECK(state.usss.front().restDiffs.count(60));
    for (int i : {8, 49, 50, 51})
        CHECK_FALSE(state.usss.back().restDiffs.count(i));
    mask[24] = 1;
    REQUIRE(MaskOps::SetMask(*f.host.GetShapeMesh("Strap"), mask));
    REQUIRE(solve().ok);
    CHECK_FALSE(state.usss.front().restDiffs.count(60));
}

TEST_CASE("Compensated trim fades the lift before the locked patch rim", "[OutfitProject][Squeeze]") {
    ProjectFixture f(.1f);
    auto* nif = f.project.GetWorkNif();
    auto strap = *nif->GetVertsForShape(f.skirt);
    for (auto& p : strap)
        p.x = 4.85f + .03f * p.x;
    nif->SetVertsForShape(f.skirt, strap);
    f.host.BuildMeshes();
    MeshDeform::ContactMorphOptions options;
    options.depthWidth = .3f;
    options.depth = .4f;
    options.bulge = 0;
    options.smoothing = 0;
    options.compensatePatch = true;
    options.extraLift = .25f;
    UndoStateProject state;
    SqueezePatch plan;
    auto solve = [&]() {
        return f.ops.PrepareSqueeze({f.skirt}, {f.skirt}, options, 3.5f, state, SqueezeArea::Unmasked, &plan);
    };
    REQUIRE(solve().ok);
    const auto full = plan.parents.size();
    const float peak = plan.pressure.at(60);
    REQUIRE(peak < -.1f);
    options.patchCutoff = .1f;
    REQUIRE(solve().ok);
    CHECK(plan.parents.size() < full);
    CHECK(plan.pressure.at(60) == peak);
    const auto border = MeshAnalysis::NearOpenEdges(plan.positions, plan.triangles, 0, options.weldDistance);
    float edge = 0, lift = 0;
    for (const auto& t : plan.triangles) {
        if (!border[t.p1] && !border[t.p2] && !border[t.p3])
            continue;
        for (auto i : {t.p1, t.p2, t.p3})
            edge = std::max(edge, plan.deltas[i].length());
    }
    for (const auto& delta : plan.deltas)
        lift = std::max(lift, delta.length());
    CHECK(lift > .2f);
    CHECK(edge < .25f * lift);
}

TEST_CASE("A thin strap can squeeze a tight fold next to a locked patch row without compensation", "[OutfitProject][Squeeze]") {
    ProjectFixture f(.1f);
    auto* nif = f.project.GetWorkNif();
    auto body = *nif->GetVertsForShape(f.body);
    // A short, steep strip beside the fixed row folds during the fine solve.
    std::vector<float> mask(body.size());
    for (size_t i = 66; i < 77; ++i) {
        body[i].y = 5.05f;
        body[i].z = -.15f;
        mask[i] = 1;
    }
    nif->SetVertsForShape(f.body, body);
    f.host.BuildMeshes();
    REQUIRE(MaskOps::SetMask(*f.host.GetShapeMesh("Body"), mask));

    MeshDeform::ContactMorphOptions options;
    options.depth = .35f;
    options.bulge = 0;
    SqueezePatch plan;
    UndoStateProject state;
    auto result = f.ops.PrepareSqueeze({f.skirt}, {f.skirt}, options, 2.5f, state, SqueezeArea::Surface, &plan, nullptr, {f.skirt});
    INFO(result.error);
    REQUIRE(result.ok);
    REQUIRE(state.usss.size() == 2);
    CHECK(plan.bodyDiffs.empty());
    auto moved = plan.positions;
    for (size_t i = 0; i < moved.size(); ++i) {
        const auto [a, b] = plan.parents[i];
        if (mask[a] && mask[b])
            CHECK(plan.deltas[i].IsZero());
        moved[i] += plan.deltas[i];
    }
    CHECK(MeshAnalysis::CountFlippedTriangles(plan.positions, moved, plan.triangles) == 0);
    CHECK(state.usss.front().restDiffs.at(60).length() > .05f);
    CHECK_FALSE(state.usss.back().restDiffs.empty());
}

TEST_CASE("Thin straps follow the selected pressure shape across Squeeze modes", "[OutfitProject][Squeeze]") {
    const auto area = GENERATE(SqueezeArea::Surface, SqueezeArea::Unmasked, SqueezeArea::OpenEdges, SqueezeArea::Lattice, SqueezeArea::Breasts);
    const bool patch = GENERATE(false, true);
    ProjectFixture f(.1f);
    if (area == SqueezeArea::Breasts)
        f.AddBreastWeights();
    auto* nif = f.project.GetWorkNif();
    auto* band = f.project.DuplicateShape(f.skirt, "Band");
    REQUIRE(band);
    for (auto* shape : {f.skirt, band}) {
        auto verts = *nif->GetVertsForShape(shape);
        for (auto& v : verts)
            v.x = (shape == band ? 6.8f : 2.8f) + .04f * v.x;
        nif->SetVertsForShape(shape, verts);
    }
    f.host.BuildMeshes();
    MeshDeform::ContactMorphOptions options;
    options.depth = .4f;
    options.depthWidth = 2.f;
    options.smoothing = 0;
    options.bulge = 0;
    SqueezePatch plan;
    UndoStateProject state;
    auto solve = [&](const std::vector<NiShape*>& thin) {
        auto result = f.ops.PrepareSqueeze({f.skirt, band}, {band}, options, .8f, state, area, patch ? &plan : nullptr, nullptr, thin);
        INFO(result.error);
        REQUIRE(result.ok);
        REQUIRE(state.usss.size() == 2);
        CHECK(state.usss.back().shapeName == "Band");
        return state.usss.front().restDiffs;
    };
    const auto base = solve({});
    const auto marked = solve({band});
    CHECK(marked.at(62).length() > base.at(62).length()); // x = 7
    CHECK(marked.at(58).DistanceTo(base.at(58)) < .0001f); // x = 3
    auto* mesh = f.host.GetShapeMesh("Band");
    REQUIRE(mesh);
    std::vector<float> mask(mesh->nVerts);
    mask[24] = 1;
    REQUIRE(MaskOps::SetMask(*mesh, mask));
    solve({band});
    CHECK_FALSE(state.usss.back().restDiffs.count(24));
}

TEST_CASE("Squeeze accepts masked and unpainted pressure shapes together", "[OutfitProject][Squeeze]") {
    const auto area = GENERATE(SqueezeArea::Surface, SqueezeArea::Unmasked, SqueezeArea::OpenEdges, SqueezeArea::Lattice);
    const bool patch = GENERATE(false, true);
    ProjectFixture f(.1f);
    auto* nif = f.project.GetWorkNif();
    auto* band = f.project.DuplicateShape(f.skirt, "Band");
    REQUIRE(band);
    auto verts = *nif->GetVertsForShape(band);
    for (auto& v : verts)
        v.x = 7 + .2f * v.x;
    nif->SetVertsForShape(band, verts);
    f.host.BuildMeshes();
    auto* mesh = f.host.GetShapeMesh("Skirt");
    REQUIRE(mesh);
    std::vector<float> mask(mesh->nVerts);
    for (int i = 0; i < mesh->nVerts; ++i)
        mask[i] = i % 7 >= 2 ? 1.f : 0.f;
    REQUIRE(MaskOps::SetMask(*mesh, mask));
    MeshDeform::ContactMorphOptions options;
    options.depth = .3f;
    options.depthWidth = .6f;
    options.smoothing = 0;
    options.bulge = 0;
    UndoStateProject state;
    SqueezePatch plan;
    auto solve = [&](const std::vector<NiShape*>& shapes) {
        auto result = f.ops.PrepareSqueeze(shapes, {}, options, .6f, state, area, patch ? &plan : nullptr);
        INFO(result.error);
        REQUIRE(result.ok);
        REQUIRE(state.usss.size() == 1);
    };
    solve({f.skirt, band});
    const auto& pressure = state.usss.front().restDiffs;
    CHECK(pressure.count(56)); // x = 1, free strip of Skirt
    CHECK_FALSE(pressure.count(60)); // x = 5, masked on Skirt
    CHECK(pressure.count(63)); // x = 8, unpainted Band
    mesh->MaskFill(1.f);
    solve({band});
    const auto bandOnly = state.usss.front().restDiffs;
    const auto bandPatch = plan.deltas;
    solve({f.skirt, band});
    CHECK(state.usss.front().restDiffs == bandOnly);
    CHECK(plan.deltas == bandPatch);
}

TEST_CASE("Soft pressure masks also scale exposed bulges", "[OutfitProject][Squeeze]") {
    const auto area = GENERATE(SqueezeArea::Surface, SqueezeArea::Lattice, SqueezeArea::Unmasked, SqueezeArea::OpenEdges, SqueezeArea::Breasts);
    const bool patch = GENERATE(false, true);
    ProjectFixture f(-.1f);
    auto* nif = f.project.GetWorkNif();
    auto verts = *nif->GetVertsForShape(f.skirt);
    for (auto& v : verts)
        v.x = 4.5f + .1f * v.x;
    nif->SetVertsForShape(f.skirt, verts);
    if (area == SqueezeArea::Breasts)
        f.AddBreastWeights();
    f.host.BuildMeshes();
    MeshDeform::ContactMorphOptions options;
    options.depth = options.depthWidth = .3f;
    options.bulge = .25f;
    options.smoothing = 0;
    options.tentDistance = 0;
    UndoStateProject state;
    SqueezePatch plan;
    auto solve = [&] {
        REQUIRE(f.ops.PrepareSqueeze({f.skirt}, {}, options, .7f, state, area, patch ? &plan : nullptr).ok);
        return state.usss.front().restDiffs.at(62).z; // Two units outside the band
    };
    const float full = solve();
    REQUIRE(full < -.01f);
    f.host.GetShapeMesh("Skirt")->MaskFill(.99f);
    CHECK(solve() == Catch::Approx(.01f * full).margin(.00001f));
}

TEST_CASE("A nearby shape without contact cannot unlock a masked pressure point", "[OutfitProject][Squeeze]") {
    const auto area = GENERATE(SqueezeArea::Surface, SqueezeArea::Unmasked, SqueezeArea::Lattice);
    const bool patch = GENERATE(false, true);
    ProjectFixture f(-.1f);
    auto* nif = f.project.GetWorkNif();
    auto* other = f.project.DuplicateShape(f.skirt, "Other");
    REQUIRE(other);
    auto verts = *nif->GetVertsForShape(other);
    for (auto& v : verts)
        v.z = 1.5f; // Inside tent distance but behind the surface
    nif->SetVertsForShape(other, verts);
    f.host.BuildMeshes();
    auto* mesh = f.host.GetShapeMesh("Skirt");
    std::vector<float> mask(mesh->nVerts);
    mask[24] = 1;
    REQUIRE(MaskOps::SetMask(*mesh, mask));
    MeshDeform::ContactMorphOptions options;
    options.depth = .3f;
    options.bulge = 0;
    UndoStateProject state;
    SqueezePatch plan;
    REQUIRE_FALSE(f.ops.PrepareSqueeze({other}, {}, options, 2.5f, state, area, patch ? &plan : nullptr).ok);
    REQUIRE(f.ops.PrepareSqueeze({f.skirt, other}, {}, options, 2.5f, state, area, patch ? &plan : nullptr).ok);
    CHECK_FALSE(state.usss.front().restDiffs.count(60));
}

TEST_CASE("Soft masks fade the body gap while clearing the fixed skin inset", "[OutfitProject][Squeeze]") {
    ProjectFixture f(-.1f);
    const auto shape = GENERATE("Body", "Skirt");
    const auto mask = GENERATE(.5f, .9f, .99f);
    f.host.GetShapeMesh(shape)->MaskFill(mask);
    MeshDeform::ContactMorphOptions options;
    options.depth = .3f;
    options.bulge = 0;
    options.affectBody = true;
    options.bodyGap = .05f;
    UndoStateProject state;
    SqueezePatch plan;
    REQUIRE(f.ops.PrepareSqueeze({f.skirt}, {}, options, 1.5f, state, SqueezeArea::Surface, &plan).ok);
    const auto it = std::find_if(plan.parents.begin(), plan.parents.end(), [](const auto& e) { return e.p1 == 60 && e.p2 == 60; });
    REQUIRE(it != plan.parents.end());
    const auto i = it - plan.parents.begin();
    const float gap = plan.bodyDiffs.at(60).z - (plan.positions[i].z + plan.deltas[i].z);
    CHECK(gap == Catch::Approx(options.bodyGap * (1 - mask)).margin(.00001f));
}

TEST_CASE("Only contributing shapes determine the skin patch slot", "[OutfitProject][Squeeze]") {
    ProjectFixture f(.1f);
    auto* nif = f.project.GetWorkNif();
    auto* band = f.project.DuplicateShape(f.skirt, "Band");
    REQUIRE(band);
    auto verts = *nif->GetVertsForShape(band);
    for (auto& v : verts)
        v.x = 4 + .2f * v.x;
    nif->SetVertsForShape(band, verts);
    nifly::NiVector<nifly::BSDismemberSkinInstance::PartitionInfo> slot(1);
    slot[0].partID = 34;
    nif->SetShapePartitions(band, slot, std::vector<int>(band->GetNumTriangles(), 0));
    slot[0].partID = 32;
    nif->SetShapePartitions(f.skirt, slot, std::vector<int>(f.skirt->GetNumTriangles(), 0));
    const bool masked = GENERATE(false, true);
    if (!masked) {
        auto distantVerts = *nif->GetVertsForShape(f.skirt);
        for (auto& v : distantVerts)
            v.z = 5.f;
        nif->SetVertsForShape(f.skirt, distantVerts);
    }
    f.host.BuildMeshes();
    if (masked)
        f.host.GetShapeMesh("Skirt")->MaskFill(1.f);
    UndoStateProject state;
    SqueezePatch plan;
    const std::vector<NiShape*> shapes{f.skirt, band};
    MeshDeform::ContactMorphOptions options;
    options.bulge = 0;
    options.smoothing = 0;
    const auto area = GENERATE(SqueezeArea::Surface, SqueezeArea::Lattice, SqueezeArea::Unmasked);
    REQUIRE(f.ops.PrepareSqueeze(shapes, {}, options, 1.f, state, area, &plan).ok);
    REQUIRE(f.ops.CreateSqueezePatch(state, plan, "Press", shapes).ok);
    std::vector<int> assignments;
    REQUIRE(nif->GetShapePartitions(nif->FindBlockByName<NiShape>("Press Skin"), slot, assignments));
    REQUIRE(slot.size() == 1);
    CHECK(slot[0].partID == 34);
}
