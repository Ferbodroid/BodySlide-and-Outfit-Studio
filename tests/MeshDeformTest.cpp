#include "components/MeshAnalysis.h"
#include "components/MeshDeform.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>

using nifly::Triangle;
using nifly::Vector3;

namespace {
constexpr float Pi = 3.14159265358979f;

// Flat grid in the XY plane with (n + 1) x (n + 1) vertices spaced by step
void MakeGrid(int n, float step, std::vector<Vector3>& verts, std::vector<Triangle>& tris) {
	verts.clear();
	tris.clear();
	for (int y = 0; y <= n; y++)
		for (int x = 0; x <= n; x++)
			verts.emplace_back(x * step, y * step, 0.0f);

	for (int y = 0; y < n; y++) {
		for (int x = 0; x < n; x++) {
			uint16_t i = static_cast<uint16_t>(y * (n + 1) + x);
			uint16_t right = i + 1;
			uint16_t up = static_cast<uint16_t>(i + n + 1);
			tris.emplace_back(i, right, up);
			tris.emplace_back(right, static_cast<uint16_t>(up + 1), up);
		}
	}
}

// Sphere around the origin with rings of segments vertices between the poles, normals pointing outwards
void MakeSphere(float radius, int rings, int segments, std::vector<Vector3>& verts, std::vector<Triangle>& tris) {
	verts.clear();
	tris.clear();
	verts.emplace_back(0.0f, 0.0f, radius);
	for (int r = 1; r < rings; r++) {
		float theta = Pi * r / rings;
		for (int s = 0; s < segments; s++) {
			float phi = 2.0f * Pi * s / segments;
			verts.emplace_back(radius * std::sin(theta) * std::cos(phi), radius * std::sin(theta) * std::sin(phi), radius * std::cos(theta));
		}
	}
	const uint16_t south = static_cast<uint16_t>(verts.size());
	verts.emplace_back(0.0f, 0.0f, -radius);

	auto ring = [segments](int r, int s) { return static_cast<uint16_t>(1 + (r - 1) * segments + (s % segments)); };
	for (int s = 0; s < segments; s++) {
		tris.emplace_back(0, ring(1, s), ring(1, s + 1));
		for (int r = 1; r < rings - 1; r++) {
			tris.emplace_back(ring(r, s), ring(r + 1, s), ring(r + 1, s + 1));
			tris.emplace_back(ring(r, s), ring(r + 1, s + 1), ring(r, s + 1));
		}
		tris.emplace_back(south, ring(rings - 1, s + 1), ring(rings - 1, s));
	}
}
} // namespace

TEST_CASE("Squeeze compensation fades over the same surface distance after subdivision", "[MeshDeform][Squeeze]") {
    for (int n : {8, 16, 32}) {
        CAPTURE(n);
        std::vector<Vector3> body;
        std::vector<Triangle> tris;
        MakeGrid(n, 4.f / n, body, tris);
        std::vector<float> support(body.size(), 1.f);
        for (int row = 0; row <= n; ++row) {
            support[row * (n + 1)] = 0;
            support[row * (n + 1) + n] = 0;
        }
        const int start = (n / 2) * (n + 1);
        std::vector<Vector3> normals(body.size(), Vector3(0, 0, 1)), motion(body.size());
        motion[start + n / 2].z = -.4f;
        auto lift = [&] { return MeshDeform::PatchLift(body, tris, normals, motion, support, 4.f, 2.f, .02f, {}); };
        const auto result = lift();
        REQUIRE(result.size() == body.size());
        // Sample both sides at equal physical intervals, independent of edge count.
        for (int i = 0; i <= 4; ++i) {
            const float t = i / 4.f;
            const float expected = .42f * t * t * (3 - 2 * t);
            CHECK(result[start + i * n / 8].z == Catch::Approx(expected).margin(1e-5));
            CHECK(result[start + n - i * n / 8].z == Catch::Approx(expected).margin(1e-5));
        }

        // A dent beside the fixed rim still needs its own clearance.
        motion[start + 1].z = -.2f;
        const auto nearRim = lift();
        REQUIRE(nearRim.size() == body.size());
        CHECK(nearRim[start + 1].z == Catch::Approx(.22f));
        CHECK(nearRim[start].IsZero());
    }
}

TEST_CASE("Squeeze compensation reaches every active seam copy when the first is masked", "[MeshDeform][Squeeze]") {
    const size_t count = 512;
    std::vector<Vector3> body(count), motion(count), normals(count, Vector3(0, 0, 1));
    std::vector<float> support(count, 1.f);
    support.front() = 0;
    motion.back().z = -.4f;
    const auto seams = MeshAnalysis::CoincidentGroups(body, .0001f);
    const auto lift = MeshDeform::PatchLift(body, {}, normals, motion, support, 4.f, 2.f, .02f, seams);
    REQUIRE(lift.size() == count);
    CHECK(lift.front().IsZero());
    for (size_t i = 1; i < count; ++i)
        CHECK(lift[i].z == Catch::Approx(.42f));
}

TEST_CASE("A nearby panel cannot reverse a thin strap during Squeeze smoothing", "[MeshDeform][Squeeze]") {
    std::vector<Vector3> body;
    std::vector<Triangle> tris;
    MakeGrid(48, .25f, body, tris);
    const std::vector<Vector3> cloth{
        {1, 3.9f, .1f}, {11, 3.9f, .1f}, {1, 4.1f, .1f}, {11, 4.1f, .1f},
        {1, 6.5f, .1f}, {11, 6.5f, .1f}, {1, 11.5f, .1f}, {11, 11.5f, .1f}};
    const std::vector<Triangle> faces{{0, 1, 2}, {1, 3, 2}, {4, 5, 6}, {5, 7, 6}};
    const std::vector<bool> thin{true, true, false, false};
    MeshDeform::ContactSampling sampling;
    sampling.thinFaces = &thin;
    MeshDeform::ContactMorphOptions options;
    options.contactDistance = .25f;
    const auto morph = MeshDeform::MakeContactMorph(body, tris, cloth, faces, nullptr, options, 1.f, sampling);
    const MeshDeform::ContactSampler sampler(body, tris, 2.5f);
    const auto movement = sampler.Sample(morph.deltas, {{6, 4, .1f}, {6, 9, .1f}});
    REQUIRE(movement.size() == 2);
    CHECK(movement[0].z < -.01f);
    CHECK(movement[1].z < movement[0].z);
}

TEST_CASE("Automatic breast squeeze separates contact, bone influence and outward swell", "[MeshDeform][Squeeze]") {
    std::vector<Vector3> rest, cover;
    std::vector<Triangle> tris, cloth;
    MakeGrid(24, 0.5f, rest, tris);
    MakeGrid(8, 0.5f, cover, cloth);
    for (auto& p : cover)
        p += Vector3(1.0f, 4.0f, 0.1f);

    std::unordered_map<uint16_t, float> left, right;
    for (uint16_t i = 0; i < rest.size(); i++) {
        if (rest[i].x < 6.0f)
            left[i] = 0.4f;
        if (rest[i].x > 6.0f)
            right[i] = 0.8f;
    }
    MeshAnalysis::BoneWeightMap bones{{"L Breast01", &left}, {"L Breast02", &left}, {"NPC R Breast [RBrst]", &right}};
    MeshDeform::ContactMorphOptions options;
    options.tentDistance = 0;
    auto solve = [&](const std::vector<Vector3>& active) {
        return MeshDeform::BreastDeltas(rest, active, tris, bones, cover, cloth, options);
    };
    const auto d = solve(rest);
    REQUIRE(d.size() == rest.size());
    const int center = 12 * 25 + 6;
    REQUIRE(std::abs(d[center].z) > 0.1f);
    bool bulge = false, movedOtherSide = false;
    for (size_t i = 0; i < d.size(); i++) {
        if (rest[i].x >= 6.0f)
            movedOtherSide |= !d[i].IsZero(true);
        if (d[i].z * d[center].z < 0.0f)
            bulge = true;
    }
    CHECK(bulge);
    CHECK_FALSE(movedOtherSide);

    options.bulge = 0;
    const auto compression = solve(rest);
    REQUIRE(compression.size() == rest.size());
    CHECK(compression[center].z == Catch::Approx(d[center].z));
    CHECK(std::none_of(compression.begin(), compression.end(), [&](const Vector3& p) { return p.z * d[center].z < 0.0f; }));

    // A uniformly larger preset should keep the same pressure profile across the cup.
    auto larger = rest;
    auto largerCover = cover;
    for (auto& p : larger)
        p *= 1.5f;
    for (auto& p : largerCover)
        p *= 1.5f;
    const auto scaled = MeshDeform::BreastDeltas(rest, larger, tris, bones, largerCover, cloth, options);
    REQUIRE(scaled.size() == rest.size());
    CHECK(scaled[center - 3].z == Catch::Approx(compression[center - 3].z).margin(1e-5f));

    // Moving the reference away in the current preset must disable contact.
    auto distantBody = rest;
    for (auto& p : distantBody)
        p.z -= 5.0f;
    CHECK(solve(distantBody).empty());
    bones = {{"NPC R Breast [RBrst]", &right}};
    CHECK(solve(rest).empty());
    bones = {{"NPC Spine2", &left}};
    CHECK(solve(rest).empty());
}

TEST_CASE("Breast squeeze follows narrow bands and fades at the upper strap attachment", "[MeshDeform][Squeeze]") {
    std::vector<Vector3> body, garment;
    std::vector<Triangle> tris, cloth;
    MakeGrid(24, 0.5f, body, tris);
    std::unordered_map<uint16_t, float> weights;
    for (uint16_t i = 0; i < body.size(); ++i)
        weights[i] = 1.f;
    MeshAnalysis::BoneWeightMap bones{{"L Breast01", &weights}};
    MeshDeform::ContactMorphOptions options;
    auto solve = [&](Vector3 up) {
        auto d = MeshDeform::BreastDeltas(body, body, tris, bones, garment, cloth, options, nullptr, up);
        REQUIRE(d.size() == body.size());
        return d;
    };

    // Identical strips above and below the center. Reverse world up in
    // reference coordinates to exchange their roles without changing contact.
    for (float y : {3.5f, 8.5f}) {
        auto i = static_cast<uint16_t>(garment.size());
        for (float dy : {-0.2f, 0.2f})
            for (float x : {4.f, 8.f})
                garment.emplace_back(x, y + dy, 0.1f);
        cloth.emplace_back(i, i + 1, i + 2);
        cloth.emplace_back(i + 1, i + 3, i + 2);
    }
    const auto ordinary = solve({0, 0, 1});
    const auto upright = solve({0, 1, 0});
    const auto reversed = solve({0, -1, 0});
    const int lower = 7 * 25 + 12, upper = 17 * 25 + 12;
    CHECK(upright[lower].length() > ordinary[lower].length());
    CHECK(upright[upper].length() < ordinary[upper].length());
    CHECK(upright[upper].dot(ordinary[upper]) > 0);
    CHECK(reversed[lower].length() < ordinary[lower].length());
    CHECK(reversed[upper].length() > ordinary[upper].length());
    CHECK(upright[12 * 25 + 12].dot(upright[lower]) <= 0);

    // A fully covered cup should retain its existing pressure profile.
    garment = body;
    cloth = tris;
    for (auto& v : garment)
        v.z += .1f;
    CHECK(solve({0, 1, 0}) == solve({0, -1, 0}));
}

TEST_CASE("Narrow breast straps use the supported pressure before trimming slider data", "[MeshDeform][Squeeze]") {
    std::vector<Vector3> body;
    std::vector<Triangle> tris;
    MakeGrid(24, .5f, body, tris);
    std::unordered_map<uint16_t, float> weights;
    for (uint16_t i = 0; i < body.size(); ++i)
        weights[i] = 1.f;
    MeshAnalysis::BoneWeightMap bones{{"L Breast01", &weights}};
    MeshDeform::ContactMorphOptions options;
    options.contactDistance = .15f;
    auto solve = [&](float y) {
        std::vector<Vector3> strap{{4, y - .02f, .1f}, {8, y - .02f, .1f}, {4, y + .02f, .1f}, {8, y + .02f, .1f}};
        return MeshDeform::BreastDeltas(body, body, tris, bones, strap, {{0, 1, 2}, {1, 3, 2}}, options, nullptr, {0, 1, 0});
    };
    SECTION("A strap above the soft tissue cannot cause a bulge without compression") {
        CHECK(solve(10).empty());
    }
    SECTION("A shallow lower strap keeps pressing across the raw contact cutoff") {
        options.depth = .05f;
        options.bulge = 0;
        float previous = 0;
        for (float width : {2.45f, 2.50f, 2.55f}) {
            CAPTURE(width);
            options.depthWidth = width;
            const auto d = solve(2);
            REQUIRE(d.size() == body.size());
            const float depth = d[4 * 25 + 12].length();
            CHECK(depth > .02f);
            if (previous > 0) {
                CHECK(depth < previous);
                CHECK(previous - depth < .002f);
            }
            previous = depth;
        }
    }
}

TEST_CASE("Breast followers correct crossings without restoring every positive gap", "[MeshDeform][Squeeze]") {
    std::vector<Vector3> body;
    std::vector<Triangle> tris;
    MakeSphere(10.0f, 20, 32, body, tris);
    std::vector<Vector3> lift(body.size(), Vector3(0, 0, 0.5f));
    std::vector<Vector3> points{{0, 0, 10.2f}, {0, 0, 11.0f}, {0, 0, 9.9f}};
    std::vector<Vector3> deltas(points.size(), Vector3(0, 0, 0.1f));
    MeshDeform::Clearance(body, tris, lift, 2.5f).Restore(points, deltas, true);
    CHECK(points[0].z + deltas[0].z >= 10.5f);
    CHECK(deltas[1].z == Catch::Approx(0.1f));
    CHECK(deltas[2].z == Catch::Approx(0.5f).margin(0.002f));
}

TEST_CASE("Cuffs clear the skin between moving corners", "[MeshDeform][Squeeze]") {
    std::vector<Vector3> body;
    std::vector<Triangle> tris;
    MakeSphere(10.0f, 20, 32, body, tris);
    const std::vector<Vector3> bulge(body.size());
    const std::vector<Vector3> sleeve{{-2, 0, 10.3f}, {2, 0, 10.3f}, {0, 3, 10.3f}};
    const std::vector<Triangle> face{{0, 1, 2}};
    // Both endpoints would clear the sphere while their midpoint cuts into it.
    std::vector<Vector3> move{{0, 0, -0.4f}, {0, 0, -0.4f}, {}};
    CHECK((sleeve[0] + move[0]).length() > 10.0f);
    const MeshDeform::Clearance clearance(body, tris, bulge, 2.5f);
    clearance.FitCuff(sleeve, face, move);
    const auto middle = (sleeve[0] + move[0] + sleeve[1] + move[1]) * 0.5f;
    CHECK(middle.z >= 10.0f);
    CHECK(middle.z < 10.3f);
    CHECK(move[2].IsZero(true));

    // One moving endpoint has to carry the full correction on a fixed edge.
    move = {{0, 0, -0.7f}, {}, {}};
    clearance.FitCuff(sleeve, face, move);
    CHECK((sleeve[0] + move[0] + sleeve[1]).z >= 20.0f);
    CHECK(move[1].IsZero(true));
    CHECK(move[2].IsZero(true));
}

TEST_CASE("Automatic cuffs use the weighted limb axis and the active surface", "[MeshDeform][Squeeze]") {
    // A limb along X, with its lower end toward negative X. The names describe
    // the rig only. The detector gets no garment name or reference vertex IDs.
    constexpr int sides = 32;
    std::vector<Vector3> body, sleeve;
    std::vector<Triangle> tris;
    std::unordered_map<uint16_t, float> upper, lower;
    for (int ring = -48; ring <= 48; ring++) {
        for (int i = 0; i < sides; i++) {
            const float angle = 2 * Pi * i / sides;
            const Vector3 radial(0, std::cos(angle), std::sin(angle));
            const auto id = static_cast<uint16_t>(body.size());
            const Vector3 center(0.25f * ring, 0, 0);
            body.push_back(center + radial * 2.0f);
            (ring < -32 ? lower : upper)[id] = 1.0f;
            if (ring <= 0 && ring >= -24)
                sleeve.push_back(center + radial * 2.1f);
            if (ring < 48) {
                const auto next = static_cast<uint16_t>(id - i + (i + 1) % sides);
                tris.emplace_back(id, next, id + sides);
                tris.emplace_back(next, next + sides, id + sides);
            }
        }
    }
    MeshAnalysis::BoneWeightMap bones{{"NPC R UpperarmTwist1 [RUt1]", &upper}, {"NPC R Forearm [RLar]", &lower}};
    auto solve = [&](const std::vector<Vector3>& garment) {
        return MeshDeform::CuffDeltas(body, body, tris, bones, garment, garment, {});
    };
    auto d = solve(sleeve);
    REQUIRE(d.size() == body.size());
    CHECK(d[46 * sides].y < -0.2f);
    CHECK(d[52 * sides].y > 0.1f);
    CHECK(d[30 * sides].IsZero(true));
    CHECK(d[64 * sides].IsZero(true));

    // Keep the normal profile on a sleeve, but put the pressure peak
    // on the band when the hem is thinner than the default peak distance.
    const std::vector<Vector3> band(sleeve.end() - 2 * sides, sleeve.end());
    auto thin = [&](const std::vector<Vector3>& garment) {
        return MeshDeform::CuffDeltas(body, body, tris, bones, garment, garment, {}, nullptr, nullptr, true);
    };
    CHECK(thin(sleeve) == d);
    const auto narrow = thin(band);
    REQUIRE(narrow.size() == body.size());
    CHECK(narrow[48 * sides].y < narrow[46 * sides].y);
    CHECK(narrow[48 * sides].y < solve(band).at(48 * sides).y);

    // A nearby piece of torso shares some upper-arm influence. It sits in
    // the bulge band and within smoothing distance of the arm.
    const auto rib = static_cast<uint16_t>(body.size());
    body.insert(body.end(), {{1, 2.5f, 0}, {1, 2.5f, 0.25f}, {1.25f, 2.5f, 0}});
    tris.emplace_back(rib, rib + 1, rib + 2);
    for (int i = 0; i < 3; i++)
        upper[rib + i] = 0.15f;
    std::vector<bool> limb;
    d = MeshDeform::CuffDeltas(body, body, tris, bones, sleeve, sleeve, {}, &limb);
    REQUIRE(d.size() == body.size());
    REQUIRE(limb.size() == body.size());
    CHECK(limb[52 * sides]);
    CHECK_FALSE(limb[rib]);
    CHECK(d[rib].IsZero(true));
    CHECK_FALSE(MeshDeform::ContactSampler(body, tris, 2.5f).Sample(d, {body[rib]}).front().IsZero(true));

    // Rotating the preset also rotates the motion, with the same vertex membership.
    auto rotated = [](std::vector<Vector3> points) {
        for (auto& p : points)
            p = Vector3(-p.y, p.x, p.z);
        return points;
    };
    bones = {{"NPC L Thigh [LThg]", &upper}, {"NPC L Calf [LClf]", &lower}};
    auto current = MeshDeform::CuffDeltas(body, rotated(body), tris, bones, sleeve, rotated(sleeve), {});
    REQUIRE(current.size() == d.size());
    CHECK(current[46 * sides].x == Catch::Approx(-d[46 * sides].y).margin(1e-5f));
    CHECK(current[52 * sides].x == Catch::Approx(-d[52 * sides].y).margin(1e-5f));

    auto loose = sleeve;
    for (auto& p : loose)
        p.y *= 3.0f;
    CHECK(MeshDeform::CuffDeltas(body, body, tris, bones, sleeve, loose, {}).empty());
    auto partial = sleeve;
    partial.erase(std::remove_if(partial.begin(), partial.end(), [](const Vector3& p) { return p.y > 0.0f; }), partial.end());
    CHECK(solve(partial).empty());

    // A garment that extends across the end of the painted region has no cuff there.
    for (auto it = upper.begin(); it != upper.end();) {
        if (body[it->first].x > -2.0f)
            it = upper.erase(it);
        else
            ++it;
    }
    CHECK(solve(sleeve).empty());
    bones.clear();
    CHECK(solve(sleeve).empty());
}

TEST_CASE("Split seams do not create pressure edges", "[MeshAnalysis][Squeeze]") {
    std::vector<Vector3> verts{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0, 0, 0}};
    std::vector<Triangle> tris{{4, 1, 2}, {0, 3, 1}, {0, 2, 3}, {1, 3, 2}};
    auto edges = MeshAnalysis::NearOpenEdges(verts, tris, 0.1f, 0.001f);
    CHECK(edges == std::vector<bool>(verts.size(), false));
    tris.pop_back();
    edges = MeshAnalysis::NearOpenEdges(verts, tris, 0.1f, 0.001f);
    CHECK(edges == std::vector<bool>{false, true, true, true, false});

    std::vector<Vector3> combined(2);
    std::vector<Triangle> faces;
    REQUIRE(MeshAnalysis::AppendSurface(verts, tris, combined, faces));
    CHECK(faces.front().p1 == 6);
    tris.back().p1 = 5;
    CHECK_FALSE(MeshAnalysis::AppendSurface(verts, tris, combined, faces));
    CHECK(combined.size() == 7);
    CHECK(faces.size() == 3);
}

TEST_CASE("Squeeze reaches a raised cover only along outward rays", "[MeshDeform][Squeeze]") {
    std::vector<Vector3> body, cover;
    std::vector<Triangle> bodyTris, coverTris;
    MakeSphere(10.0f, 20, 32, body, bodyTris);
    MakeSphere(11.0f, 24, 40, cover, coverTris);
    MeshDeform::ContactMorphOptions options;
    auto covered = [&]() {
        return MeshDeform::MakeContactMorph(body, bodyTris, cover, coverTris, nullptr, options).covered;
    };
    CHECK(covered() == body.size());
    options.tentDistance = 0.0f;
    CHECK(covered() == 0);
    options.tentDistance = 2.0f;
    MakeSphere(9.0f, 24, 40, cover, coverTris);
    CHECK(covered() == 0);
}

TEST_CASE("Flipped triangles are turned back by smoothing the change around them", "[MeshDeform]") {
	std::vector<Vector3> before;
	std::vector<Triangle> tris;
	MakeGrid(12, 1.0f, before, tris);

	// A gentle bump everywhere, and one vertex pushed past its neighbor, which folds the triangles around it
	std::vector<Vector3> after = before;
	for (auto& v : after)
		v.z += 0.5f * std::sin(v.x * 0.5f) * std::cos(v.y * 0.5f);
	const int folded = 6 * 13 + 6;
	after[folded].x += 1.7f;

	std::vector<Vector3> fixed = after;
	MeshDeform::UntangleResult result = MeshDeform::UntangleFlips(before, fixed, tris, nullptr, MeshDeform::UntangleOptions());
	CHECK(result.flippedBefore > 0);
	CHECK(result.flippedAfter == 0);
	CHECK(MeshAnalysis::CountFlippedTriangles(before, fixed, tris) == 0);
	CHECK(result.movedVertices > 0);

	// The bump stays where the fold wasn't
	CHECK(fixed[0].z == Catch::Approx(after[0].z));
	CHECK(fixed[12 * 13 + 12].z == Catch::Approx(after[12 * 13 + 12].z));
}

TEST_CASE("Flipped triangles stay when every vertex is masked", "[MeshDeform]") {
	std::vector<Vector3> before;
	std::vector<Triangle> tris;
	MakeGrid(8, 1.0f, before, tris);
	std::vector<Vector3> after = before;
	after[4 * 9 + 4].x += 1.7f;

	std::vector<float> freedom(before.size(), 0.0f);
	std::vector<Vector3> fixed = after;
	MeshDeform::UntangleResult result = MeshDeform::UntangleFlips(before, fixed, tris, &freedom, MeshDeform::UntangleOptions());
	CHECK(result.flippedBefore > 0);
	CHECK(result.flippedAfter == result.flippedBefore);
	CHECK(result.movedVertices == 0);
	CHECK(fixed[4 * 9 + 4].x == Catch::Approx(after[4 * 9 + 4].x));
}

TEST_CASE("A cover presses the body in under it and makes it swell past its edge", "[MeshDeform]") {
	std::vector<Vector3> body;
	std::vector<Triangle> bodyTris;
	MakeSphere(10.0f, 40, 64, body, bodyTris);

	// A cap over the top of the sphere, a little outside it
	std::vector<Vector3> cover;
	std::vector<Triangle> coverTris;
	MakeSphere(10.2f, 40, 64, cover, coverTris);
	std::vector<Triangle> cap;
	for (auto& t : coverTris)
		if (cover[t.p1].z > 7.0f && cover[t.p2].z > 7.0f && cover[t.p3].z > 7.0f)
			cap.push_back(t);

	MeshDeform::ContactMorphOptions options;
	MeshDeform::ContactMorph morph = MeshDeform::MakeContactMorph(body, bodyTris, cover, cap, nullptr, options);
	REQUIRE(morph.covered > 0);

	// The top sinks in by the full depth, along the inward normal
	CHECK(morph.deltas[0].z == Catch::Approx(-options.depth).margin(0.05f));
	CHECK(morph.maxDepth == Catch::Approx(options.depth).margin(0.05f));

	// Past the edge of the cap the body swells out, and far away it stays
	CHECK(morph.maxBulge > options.bulge * 0.5f);
	CHECK(morph.maxBulge <= options.bulge + 1e-4f);
	const size_t south = body.size() - 1;
	CHECK(morph.deltas[south].length() < 1e-4f);

	bool swellsBelowEdge = false;
	for (size_t i = 0; i < body.size(); i++)
		if (body[i].z < 7.0f && body[i].z > 4.0f && morph.offsets[i] > options.bulge * 0.5f)
			swellsBelowEdge = true;
	CHECK(swellsBelowEdge);

	// Masked vertices stay
	std::vector<float> freedom(body.size(), 1.0f);
	freedom[0] = 0.0f;
	MeshDeform::ContactMorph masked = MeshDeform::MakeContactMorph(body, bodyTris, cover, cap, &freedom, options);
	CHECK(masked.deltas[0].length() < 1e-6f);
}

TEST_CASE("Squeeze smooths a sharp displacement without moving distant pieces", "[MeshDeform][Squeeze]") {
    std::vector<Vector3> verts;
    std::vector<Triangle> tris;
    MakeGrid(10, 0.1f, verts, tris);
    std::vector<Vector3> deltas(verts.size());
    const size_t center = 5 * 11 + 5;
    deltas[center].x = 0.25f;
    auto moved = verts;
    moved[center] += deltas[center];
    REQUIRE(MeshAnalysis::CountFlippedTriangles(verts, moved, tris) > 0);

    const MeshDeform::ContactSampler sampler(verts, tris, .4f);
    auto smooth = sampler.Sample(deltas, verts);
    for (size_t i = 0; i < verts.size(); i++)
        moved[i] = verts[i] + smooth[i];
    CHECK(MeshAnalysis::CountFlippedTriangles(verts, moved, tris) == 0);
    CHECK(smooth[center].x > 0.0f);
    CHECK(smooth[center - 1].x > 0.0f);

    auto follow = sampler.Sample(deltas, {verts[center], Vector3(0.5f, 0.5f, 2.0f)});
    CHECK(follow[0] == smooth[center]);
    CHECK(follow[1].IsZero());
}

TEST_CASE("Shapes on a body follow its morph and those far from it don't", "[MeshDeform]") {
	std::vector<Vector3> body;
	std::vector<Triangle> tris;
	MakeGrid(10, 1.0f, body, tris);
	std::vector<Vector3> bodyDeltas(body.size(), Vector3(0.0f, 0.0f, -1.0f));

	std::vector<Vector3> points = {Vector3(5.0f, 5.0f, 0.3f), Vector3(5.5f, 4.5f, 0.1f), Vector3(5.0f, 5.0f, 6.0f)};
	std::vector<Vector3> deltas = MeshDeform::FollowDeltas(body, tris, bodyDeltas, points, {}, 2.0f);
	CHECK(deltas[0].z == Catch::Approx(-1.0f).margin(1e-4f));
	CHECK(deltas[1].z == Catch::Approx(-1.0f).margin(1e-4f));
	CHECK(deltas[2].length() < 1e-6f);

	// A point moves like the body right under it, not like the body around it
	for (size_t i = 0; i < body.size(); i++)
		bodyDeltas[i] = Vector3(0.0f, 0.0f, -body[i].x * 0.1f);
	deltas = MeshDeform::FollowDeltas(body, tris, bodyDeltas, {Vector3(3.0f, 5.0f, 0.2f)}, {}, 2.0f);
	CHECK(deltas[0].z == Catch::Approx(-0.3f).margin(1e-4f));
}

TEST_CASE("A thin strap that barely presses in makes little swell", "[MeshDeform]") {
	std::vector<Vector3> body;
	std::vector<Triangle> bodyTris;
	MakeGrid(40, 0.5f, body, bodyTris);

	// A strap 1 wide across the middle, just above the body
	std::vector<Vector3> strap;
	std::vector<Triangle> strapTris;
	MakeGrid(40, 0.5f, strap, strapTris);
	std::vector<Triangle> band;
	for (auto& t : strapTris)
		if (strap[t.p1].y >= 9.25f && strap[t.p1].y <= 10.25f && strap[t.p2].y >= 9.25f && strap[t.p2].y <= 10.25f && strap[t.p3].y >= 9.25f && strap[t.p3].y <= 10.25f)
			band.push_back(t);
	for (auto& v : strap)
		v.z += 0.1f;

	MeshDeform::ContactMorphOptions options;
	MeshDeform::ContactMorph morph = MeshDeform::MakeContactMorph(body, bodyTris, strap, band, nullptr, options);
	REQUIRE(morph.covered > 0);
	CHECK(morph.maxDepth < options.depth * 0.2f);
	CHECK(morph.maxBulge < options.bulge * 0.2f);
}

TEST_CASE("Open rims lock all welded UV copies at zero distance", "[MeshDeform][Squeeze]") {
    std::vector<Vector3> points{{0,0,0}, {5,0,0}, {0,5,0}, {5,5,0}, {5.00002f,0,0}, {0,5.00002f,0}};
    const auto rim = MeshAnalysis::NearOpenEdges(points, {{0,1,2}, {4,3,5}}, 0, 1e-4f);
    CHECK(rim == std::vector<bool>(6, true));
}
