#include "OutfitProjectFixture.h"
#include "components/OriginTransform.h"
#include "components/TweakBrush.h"
#include "render/CursorDepth.h"

#include <catch2/catch_approx.hpp>

#include <algorithm>
#include <cmath>
#include <iterator>

using namespace ProjectTest;

TEST_CASE("Cursor depth favors the front mesh even when its vertices are farther away", "[Cursor]") {
	const Vector3 eye{0, 0, 5};
	const Vector3 front[] = {{-10, -10, 1}, {10, -10, 1}, {0, 10, 1}};
	const Vector3 back[] = {{-1, -1, 0}, {1, -1, 0}, {0, 1, 0}};
	Triangle face{0, 1, 2};
	Vector3 nearHit, farHit;
	REQUIRE(face.IntersectRay(front, eye, {0, 0, -1}, nullptr, &nearHit));
	REQUIRE(face.IntersectRay(back, eye, {0, 0, -1}, nullptr, &farHit));
	REQUIRE(front[2].DistanceTo(eye) > back[2].DistanceTo(eye));
	CursorDepth frontFirst, backFirst;
	CHECK(frontFirst.Accept(eye, nearHit));
	CHECK_FALSE(frontFirst.Accept(eye, farHit));
	CHECK(backFirst.Accept(eye, farHit));
	CHECK(backFirst.Accept(eye, nearHit));
}

TEST_CASE("Individual origins preserve the mirror seam", "[Origins]") {
	nifly::Matrix4 transform;
	SECTION("Move") {
		transform.Translate(3, 4, 0);
	}
	SECTION("Rotate") {
		transform.Rotate(1.5707963f, 0, 0, 1);
	}
	SECTION("Scale") {
		transform.Scale(2, 3, 1);
	}
	const Vector3 point{0, 2, 1};
	const Vector3 center{1, 0, 0};
	const auto direct = center + transform * (point - center);
	REQUIRE(std::fabs(direct.x) > nifly::EPSILON);
	for (bool mirrored : {false, true}) {
		const Vector3 pivot{mirrored ? -1.0f : 1.0f, 0, 0};
		const auto result = TransformOriginPoint(point, pivot, {}, transform, false, mirrored, true, 0, true);
		CHECK(result.x == 0);
		CHECK(result.y == Catch::Approx(direct.y));
		CHECK(result.z == Catch::Approx(direct.z));
	}
	CHECK(TransformOriginPoint(point, center, {}, transform, false, false, false, 0, true).x == direct.x);
}

TEST_CASE("An origin on an offset mirror plane transforms both sides", "[Origins]") {
	nifly::Matrix4 move;
	move.Translate(1, 2, 0);
	for (bool right : {true, false}) {
		auto apply = [&](float x) { return TransformOriginPoint({x, 0, 0}, {5, 0, 0}, {}, move, true, false, true, 5, right); };
		CHECK(apply(5).x == 5);
		CHECK(apply(7).x == (right ? 8 : 6));
		CHECK(apply(3).x == (right ? 2 : 4));
		CHECK(apply(3).y == 2);
	}
}

TEST_CASE("Origin radius picking covers gaps between samples and degenerate edges", "[Origins]") {
	CHECK(OriginSegmentDistance({13, 1}, {0, 0}, {26, 0}) == Catch::Approx(1.f));
	CHECK(OriginSegmentDistance({34, 0}, {0, 0}, {26, 0}) == Catch::Approx(8.f));
	CHECK(OriginSegmentDistance({3, 4}, {}, {}) == Catch::Approx(5.f));
}

TEST_CASE("Mesh vertex anchor centroid is averaged in model space", "[Mesh]") {
	ProjectFixture f;
	Mesh* body = f.host.GetShapeMesh("Body");
	Mesh* skirt = f.host.GetShapeMesh("Skirt");
	REQUIRE(body);
	REQUIRE(skirt);
	REQUIRE(body->nVerts >= 2);
	REQUIRE(skirt->nVerts >= 1);

	body->verts[0] = Vector3(1.0f, 0.0f, 0.0f);
	body->verts[1] = Vector3(3.0f, 0.0f, 0.0f);
	skirt->verts[0] = Vector3(0.0f, 1.0f, 0.0f);

	nifly::MatTransform bodyTransform;
	bodyTransform.translation = Vector3(10.0f, 0.0f, 0.0f);
	bodyTransform.scale = 2.0f;
	body->SetXformMeshToModel(bodyTransform);

	nifly::MatTransform skirtTransform;
	skirtTransform.translation = Vector3(0.0f, 20.0f, 0.0f);
	skirtTransform.scale = 3.0f;
	skirt->SetXformMeshToModel(skirtTransform);

	Vector3 singleCenter;
	REQUIRE(CalculateMeshVertexAnchorCentroid({{body, 0}}, singleCenter));
	CHECK(singleCenter.x == Catch::Approx(12.0f));
	CHECK(singleCenter.y == Catch::Approx(0.0f));

	Vector3 center;
	std::vector<MeshVertexAnchorRef> anchors{{body, 0}, {body, 1}, {skirt, 0}};
	REQUIRE(CalculateMeshVertexAnchorCentroid(anchors, center));
	CHECK(center.x == Catch::Approx(28.0f / 3.0f));
	CHECK(center.y == Catch::Approx(23.0f / 3.0f));
	CHECK(center.z == Catch::Approx(0.0f));

	// Only the skirt vertex moves. Its displacement in model space is
	// divided by the total number of anchors, including both body vertices.
	skirt->verts[0].y += 2.0f;
	REQUIRE(CalculateMeshVertexAnchorCentroid(anchors, center));
	CHECK(center.y == Catch::Approx(29.0f / 3.0f));
	REQUIRE(CalculateMeshVertexAnchorCentroid({{skirt, 0}}, singleCenter));
	CHECK(singleCenter.y == Catch::Approx(29.0f));

	Vector3 unchanged(5.0f, 6.0f, 7.0f);
	CHECK_FALSE(CalculateMeshVertexAnchorCentroid({{body, body->nVerts}}, unchanged));
	CHECK(unchanged.x == Catch::Approx(5.0f));
	CHECK(unchanged.y == Catch::Approx(6.0f));
	CHECK(unchanged.z == Catch::Approx(7.0f));
}

TEST_CASE("Gizmo transforms use individual origins and the selected mirror plane", "[GizmoOrigins]") {
	Mesh mesh;
	mesh.nVerts = 5;
	mesh.verts = std::make_unique<Vector3[]>(mesh.nVerts);
	const Vector3 initial[] = {{2, 0, 0}, {3, 0, 0}, {8, 0, 0}, {9, 0, 0}, {14, 0, 0}};
	std::copy(std::begin(initial), std::end(initial), mesh.verts.get());
	TB_XForm brush;
	brush.setMirror(false);
	brush.setStrength(1.0f);
	brush.SetInfluenceOrigins({{initial[0], 1.5f}, {initial[2], 1.5f}});
	TweakPickInfo pick{}, drag{};
	pick.center = Vector3(5, 0, 0);
	pick.origin = Vector3(6, 0, 0);
	pick.normal = Vector3(0, 0, 1);
	pick.view = Vector3(1, 0, 0);
	drag.origin = Vector3(5, 1, 0);
	UndoStateProject undo;
	undo.usss.resize(1);
	auto apply = [&](int type) {
		brush.SetXFormType(type);
		brush.strokeInit({&mesh}, pick, undo);
		brush.brushAction(&mesh, drag, nullptr, 0, undo.usss[0]);
	};

	SECTION("A normal-axis drag moves each region along its own normal") {
		GizmoFrame tilted{{0, 1, 0}, {0, 0, 1}, {1, 0, 0}};
		brush.SetFrame(tilted, true);
		brush.SetInfluenceOrigins({{initial[0], 1.5f, tilted}, {initial[2], 1.5f, {}}});
		pick.view = {0, 0, 1};
		drag.origin = pick.origin + tilted.z;
		apply(0);
		CHECK(mesh.verts[0].DistanceTo(initial[0] + tilted.z) < 0.0001f);
		CHECK(mesh.verts[2].DistanceTo(initial[2] + Vector3(0, 0, 1)) < 0.0001f);
		CHECK(mesh.verts[4] == initial[4]);
	}
	SECTION("Shared normal orientation scales along the tilted local Z axis") {
		GizmoFrame tilted{{0, 1, 0}, {0, 0, 1}, {1, 0, 0}};
		brush.SetFrame(tilted, true);
		brush.ClearInfluenceOrigins();
		pick.view = {0, 0, 1};
		drag.origin = pick.origin + tilted.z * 10;
		apply(2);
		for (int i = 0; i < mesh.nVerts; ++i)
			CHECK(mesh.verts[i].x == Catch::Approx(5 + 2 * (initial[i].x - 5)));
	}
	SECTION("The active right origin follows its gizmo under X Mirror") {
		brush.SetFrame({}, true, true);
		brush.setMirror(true);
		brush.SetMirrorPlaneX(5);
		drag.origin = pick.origin + Vector3(1, 0, 0);
		apply(0);
		CHECK(mesh.verts[0].x == Catch::Approx(1));
		CHECK(mesh.verts[2].x == Catch::Approx(9));
	}
	SECTION("Uniform scale begins at identity for an off-center pick") {
		pick.origin = Vector3(7, 3, 1);
		drag.origin = pick.origin;
		apply(3);
		for (int i = 0; i < mesh.nVerts; ++i)
			CHECK(mesh.verts[i].DistanceTo(initial[i]) < 0.0001f);
	}
	SECTION("Rotate the two neighborhoods independently") {
		apply(1);
		for (int i : {0, 2, 4})
			CHECK(mesh.verts[i].DistanceTo(initial[i]) < 0.0001f);
		for (int i : {1, 3}) {
			CHECK(mesh.verts[i].x == Catch::Approx(initial[i - 1].x));
			CHECK(std::fabs(mesh.verts[i].y) == Catch::Approx(1.0f));
		}
	}
	SECTION("Scale about each origin and leave outside vertices still") {
		drag.origin = Vector3(16, 0, 0);
		apply(2);
		for (int i : {0, 2, 4})
			CHECK(mesh.verts[i].DistanceTo(initial[i]) < 0.0001f);
		CHECK(mesh.verts[1].x == Catch::Approx(4.0f));
		CHECK(mesh.verts[3].x == Catch::Approx(10.0f));
	}
	SECTION("Shared pivot scales every vertex regardless of stored radii") {
		brush.ClearInfluenceOrigins();
		drag.origin = Vector3(16, 0, 0);
		apply(2);
		for (int i = 0; i < mesh.nVerts; ++i)
			CHECK(mesh.verts[i].x == Catch::Approx(5 + 2 * (initial[i].x - 5)));
	}
	SECTION("Explicit asymmetric origins retain rigid mirrored neighborhoods") {
		brush.SetMirrorPlaneX(5.1f);
		brush.setMirror(true);
		mesh.verts[4] = Vector3(7, 0, 0);
		SECTION("Move preserves both offsets on the reflected shape") {
			drag.origin = Vector3(7, 0, 0);
			apply(0);
			CHECK(mesh.verts[0].x == Catch::Approx(3));
			CHECK(mesh.verts[2].x == Catch::Approx(7));
			CHECK(mesh.verts[3].x == Catch::Approx(8));
			CHECK(mesh.verts[4].x == Catch::Approx(6));
		}
		SECTION("Opposite Z rotations about fixed origins") {
			const float angle = 15.0f * nifly::DEG2RAD;
			drag.origin = pick.center + Vector3(std::cos(angle), std::sin(angle), 0);
			apply(1);
			CHECK(mesh.verts[0].DistanceTo(initial[0]) < 0.0001f);
			CHECK(mesh.verts[2].DistanceTo(initial[2]) < 0.0001f);
			CHECK(std::fabs(mesh.verts[1].y) == Catch::Approx(std::sin(angle)));
			CHECK(mesh.verts[1].y == Catch::Approx(-mesh.verts[3].y));
			CHECK(mesh.verts[4].y == Catch::Approx(-mesh.verts[3].y));
		}
		SECTION("Mirror scale uses the same factor around each origin") {
			drag.origin = Vector3(16, 0, 0);
			apply(2);
			CHECK(mesh.verts[1].x == Catch::Approx(4));
			CHECK(mesh.verts[3].x == Catch::Approx(10));
			CHECK(mesh.verts[4].x == Catch::Approx(6));
		}
	}
	SECTION("Mirror scale around a shared pivot on the mirror plane") {
		brush.ClearInfluenceOrigins();
		brush.SetMirrorPlaneX(pick.center.x);
		brush.setMirror(true);
		drag.origin = Vector3(16, 0, 0);
		apply(2);
		for (int i = 0; i < mesh.nVerts; ++i)
			CHECK(mesh.verts[i].x == Catch::Approx(5 + 2 * (initial[i].x - 5)));
	}
	SECTION("Mirror translation reaches the reflected region around X=5") {
		brush.SetMirrorPlaneX(5);
		brush.SetInfluenceOrigins({{initial[2], 1.5f}});
		brush.setMirror(true);
		drag.origin = Vector3(7, 0, 0);
		apply(0);
		CHECK(mesh.verts[0].x == Catch::Approx(1));
		CHECK(mesh.verts[2].x == Catch::Approx(9));
		CHECK(mesh.verts[4].x == Catch::Approx(14));
	}
}

TEST_CASE("Individual origin setup chooses the mirror plane before a gizmo stroke", "[GizmoOrigins]") {
	Mesh mesh;
	mesh.nVerts = 4;
	mesh.verts = std::make_unique<Vector3[]>(4);
	mesh.verts[0] = {-3, 0, 0};
	mesh.verts[1] = {-4, 0, 0};
	mesh.verts[2] = {3, 0, 0};
	mesh.verts[3] = {4, 0, 0};
	TB_XForm brush;
	brush.setMirror(true);
	brush.SetFrame({}, false);
	TweakPickInfo start{}, end{};
	start.center = {3, 0, 0};
	start.origin = {4, 0, 0};
	start.view = {1, 0, 0};
	start.normal = {0, 0, 1};
	end.origin = {5, 0, 0};
	UndoStateProject undo;
	undo.usss.resize(1);
	auto run = [&](int type) {
		brush.SetXFormType(type);
		brush.strokeInit({&mesh}, start, undo);
		brush.brushAction(&mesh, end, nullptr, 0, undo.usss[0]);
	};
	SECTION("Normal-oriented anchors reflect local motion across the model X plane") {
		const Vector3 normals[] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}, {1, 0.00099f, 0}, {1, 0.00101f, 0}};
		auto reflect = [](Vector3 v) { return Vector3(-v.x, v.y, v.z); };
		for (auto normal : normals) {
			const auto right = FrameFromNormal(normal);
			const auto left = FrameFromNormal(reflect(normal));
			for (bool automatic : {false, true}) {
				for (int axis : {0, 1, 2}) {
					CAPTURE(normal.x, normal.y, normal.z, automatic, axis);
					mesh.verts[0] = {-3, 0, 0};
					mesh.verts[2] = start.center;
					brush.SetFrame(right, true);
					std::vector<TweakBrushInfluenceOrigin> origins{{start.center, 0.5f, right}};
					if (!automatic)
						origins.push_back({mesh.verts[0], 0.5f, left});
					REQUIRE(brush.ConfigureIndividualOrigins(origins, 0));
					start.view = {};
					start.view[axis] = 1;
					const auto move = right.ToModel(start.view);
					end.origin = start.origin + move;
					run(0);
					CHECK(mesh.verts[2].DistanceTo(start.center + move) < 1e-5f);
					CHECK(mesh.verts[0].DistanceTo(reflect(start.center + move)) < 1e-5f);
				}
			}
		}
	}
	SECTION("Uniform scale stays positive through zero") {
		brush.setMirror(false);
		for (float drag : {-10.002f, -10.0005f, -10.0f, -9.9995f, -9.998f}) {
			CAPTURE(drag);
			mesh.verts[3] = start.origin;
			end.origin = start.origin + Vector3(drag, drag, 0);
			run(3);
			const float expected = std::max(nifly::EPSILON, std::fabs(1.0f + drag / 10.0f));
			CHECK(mesh.verts[3].x - start.center.x == Catch::Approx(expected).margin(1e-6f));
		}
	}
	SECTION("A centered origin follows the initial gizmo pick for the entire stroke") {
		mesh.verts[1] = {0, 0, 0};
		start.center = {0, 0, 0};
		float expectedRadius = 4;
		int selected = 0;
		SECTION("Positive X drives outward") {}
		SECTION("Positive X without an explicit selection") {
			selected = -1;
		}
		SECTION("Negative X still drives after crossing the plane") {
			start.origin = {-0.5f, 0, 0};
			end.origin = {0.5f, 0, 0};
			expectedRadius = 2;
		}
		REQUIRE(brush.ConfigureIndividualOrigins({{start.center, 5}}, selected));
		run(0);
		CHECK(mesh.verts[0].x == Catch::Approx(-expectedRadius));
		CHECK(mesh.verts[1].x == Catch::Approx(0));
		CHECK(mesh.verts[2].x == Catch::Approx(expectedRadius));
	}
	SECTION("An unselected pair follows the initial pick unless an off-plane origin is selected") {
		start.center = {0, 0, 0};
		int selected = -1;
		float expected = 4;
		SECTION("Positive pick") {}
		SECTION("Negative pick") {
			start.origin.x = -4;
			end.origin.x = -3;
			expected = 2;
		}
		SECTION("Selected left origin overrides positive pick") {
			selected = 0;
			expected = 2;
		}
		REQUIRE(brush.ConfigureIndividualOrigins({{{-3, 0, 0}, 1}, {{3, 0, 0}, 1}}, selected));
		run(0);
		CHECK(mesh.verts[0].x == Catch::Approx(-expected));
		CHECK(mesh.verts[2].x == Catch::Approx(expected));
	}
	SECTION("Manual Pivot uses global X after an aligned individual transform") {
		const GizmoFrame tilted{{0, 1, 0}, {-1, 0, 0}, {0, 0, 1}};
		brush.SetFrame(tilted, true);
		REQUIRE(brush.ConfigureIndividualOrigins({{start.center, 0.5f, tilted}}, 0));
		end.origin = {4, 1, 0};
		run(0);
		REQUIRE(mesh.verts[2].y == Catch::Approx(1));
		const Vector3 leftBeforePivot = mesh.verts[0];
		brush.ConfigureManualPivot();
		end.origin = {5, 0, 0};
		brush.strokeInit({&mesh}, start, undo);
		brush.brushAction(&mesh, end, nullptr, 0, undo.usss[0]);
		CHECK(mesh.verts[0].DistanceTo(leftBeforePivot + Vector3(1, 0, 0)) < 1e-4f);
		CHECK(mesh.verts[2].DistanceTo({4, 1, 0}) < 1e-4f);
		CHECK(mesh.verts[3].DistanceTo({5, 0, 0}) < 1e-4f);
	}
	SECTION("Single off-center anchor reflects translation") {
		REQUIRE(brush.ConfigureIndividualOrigins({{start.center, 1.5f}}, 0));
		run(0);
		CHECK(mesh.verts[0].x == Catch::Approx(-4));
		CHECK(mesh.verts[2].x == Catch::Approx(4));
	}
	SECTION("A disabled opposite anchor does not suppress reflected rotation") {
		REQUIRE(brush.ConfigureIndividualOrigins({{{-3, 0, 0}, 0}, {start.center, 1.5f}}, 1));
		end.origin = {3, 1, 0};
		run(1);
		CHECK(mesh.verts[1].DistanceTo({-3, 1, 0}) < 1e-4f);
		CHECK(mesh.verts[3].DistanceTo({3, 1, 0}) < 1e-4f);
	}
	SECTION("Selected right anchor drives both sides without normal orientation") {
		REQUIRE(brush.ConfigureIndividualOrigins({{{-3, 0, 0}, 0.5f}, {start.center, 0.5f}}, 1));
		run(0);
		CHECK(mesh.verts[0].x == Catch::Approx(-4));
		CHECK(mesh.verts[2].x == Catch::Approx(4));
		CHECK(mesh.verts[3].x == Catch::Approx(4));
	}
	SECTION("No positive radius means no stroke or fallback whole-mesh transform") {
		REQUIRE_FALSE(brush.ConfigureIndividualOrigins({{start.center, 0}}, 0));
		run(0);
		CHECK(mesh.verts[2].x == Catch::Approx(3));
	}
}

TEST_CASE("Shared pivot rotation follows one model-space arc across transformed meshes", "[GizmoOrigins]") {
	Mesh translated, rotated;
	nifly::MatTransform first, second;
	first.translation = {10, 0, 0};
	second.translation = {0, 20, 0};
	second.rotation = nifly::RotVecToMat({1.5707963f, 0, 0});
	second.scale = 2;
	translated.SetXformMeshToModel(first);
	rotated.SetXformMeshToModel(second);

	TweakPickInfo start{}, end{};
	start.center = {10, 0, 0};
	start.origin = {11, 0, 0};
	start.normal = {0, 0, 1};
	end.origin = {10, 1, 0};
	bool mirror = false;
	SECTION("Positive quarter turn") {}
	SECTION("Negative quarter turn") {
		end.origin.y = -1;
	}
	SECTION("Mirrored quarter turn") {
		mirror = true;
	}

	const std::vector<Mesh*> meshes{&translated, &rotated};
	for (auto* mesh : meshes) {
		mesh->nVerts = 3;
		mesh->verts = std::make_unique<Vector3[]>(3);
		mesh->verts[0] = mesh->TransformPosModelToMesh(start.origin);
		mesh->verts[1] = mesh->TransformPosModelToMesh(start.center);
		mesh->verts[2] = mesh->TransformPosModelToMesh({9, 0, 0});
	}

	TB_XForm brush;
	brush.SetXFormType(1);
	brush.setMirror(mirror);
	brush.SetMirrorPlaneX(start.center.x);
	UndoStateProject undo;
	undo.usss.resize(meshes.size());
	brush.strokeInit(meshes, start, undo);
	for (size_t i = 0; i < meshes.size(); ++i) {
		Mesh* mesh = meshes[i];
		brush.brushAction(mesh, end, nullptr, 0, undo.usss[i]);
		const Vector3 opposite{10, mirror ? end.origin.y : -end.origin.y, 0};
		CHECK(mesh->TransformPosMeshToModel(mesh->verts[0]).DistanceTo(end.origin) < 1e-4f);
		CHECK(mesh->TransformPosMeshToModel(mesh->verts[1]).DistanceTo(start.center) < 1e-4f);
		CHECK(mesh->TransformPosMeshToModel(mesh->verts[2]).DistanceTo(opposite) < 1e-4f);
	}
}

TEST_CASE("Shared pivot scaling uses model axes and drag distance across meshes", "[GizmoOrigins]") {
	Mesh identity, translated, rotated, scaled;
	nifly::MatTransform transform;
	transform.translation = {10, 0, 0};
	translated.SetXformMeshToModel(transform);
	transform.rotation = nifly::RotVecToMat({0, 0, 1.5707963f});
	rotated.SetXformMeshToModel(transform);
	transform.rotation = nifly::MatTransform{}.rotation;
	transform.scale = 2;
	scaled.SetXformMeshToModel(transform);

	bool mirror = false;
	bool uniform = false;
	SECTION("Global X") {}
	SECTION("Global X with mirror") {
		mirror = true;
	}
	SECTION("Uniform") {
		uniform = true;
	}
	SECTION("Uniform with mirror") {
		uniform = mirror = true;
	}

	TweakPickInfo start{}, end{};
	start.center = {10, 0, 0};
	start.origin = {11, 0, 0};
	start.view = {1, 0, 0};
	end.origin = {21, 10, 0};
	const std::vector<Mesh*> meshes{&identity, &translated, &rotated, &scaled};
	for (auto* mesh : meshes) {
		mesh->nVerts = 3;
		mesh->verts = std::make_unique<Vector3[]>(3);
		mesh->verts[0] = mesh->TransformPosModelToMesh({11, 2, 3});
		mesh->verts[1] = mesh->TransformPosModelToMesh(start.center);
		mesh->verts[2] = mesh->TransformPosModelToMesh({9, 2, 3});
	}

	TB_XForm brush;
	brush.SetXFormType(uniform ? 3 : 2);
	brush.setMirror(mirror);
	brush.SetMirrorPlaneX(start.center.x);
	UndoStateProject undo;
	undo.usss.resize(meshes.size());
	brush.strokeInit(meshes, start, undo);
	for (size_t i = 0; i < meshes.size(); ++i) {
		CAPTURE(i);
		Mesh* mesh = meshes[i];
		brush.brushAction(mesh, end, nullptr, 0, undo.usss[i]);
		const float y = uniform ? 4 : 2;
		const float z = uniform ? 6 : 3;
		CHECK(mesh->TransformPosMeshToModel(mesh->verts[0]).DistanceTo({12, y, z}) < 1e-4f);
		CHECK(mesh->TransformPosMeshToModel(mesh->verts[1]).DistanceTo(start.center) < 1e-4f);
		CHECK(mesh->TransformPosMeshToModel(mesh->verts[2]).DistanceTo({8, y, z}) < 1e-4f);
	}
}

TEST_CASE("Gizmo strokes ignore disabled anchors and singular input", "[GizmoOrigins]") {
	Mesh mesh;
	mesh.nVerts = 2;
	mesh.verts = std::make_unique<Vector3[]>(2);
	mesh.verts[0] = {-3, 0, 0};
	mesh.verts[1] = {3, 0, 0};
	TB_XForm brush;
	brush.setMirror(false);
	UndoStateProject undo;
	undo.usss.resize(1);
	TweakPickInfo start{}, end{};
	start.origin = {1, 0, 0};
	start.view = {1, 0, 0};
	start.normal = {0, 0, 1};
	auto update = [&]() { brush.brushAction(&mesh, end, nullptr, 0, undo.usss[0]); };
	SECTION("A disabled third origin cannot shift the mirror plane") {
		brush.setMirror(true);
		REQUIRE(brush.ConfigureIndividualOrigins({{{-3, 0, 0}, 1}, {{3, 0, 0}, 1}, {{15, 0, 0}, 0}}, 1));
		brush.strokeInit({&mesh}, start, undo);
		end.origin = {2, 0, 0};
		update();
		CHECK(mesh.verts[0].x == Catch::Approx(-4));
		CHECK(mesh.verts[1].x == Catch::Approx(4));
	}
	SECTION("Crossing zero scale keeps a positive extent on each axis") {
		brush.SetXFormType(2);
		for (int axis = 0; axis < 3; ++axis) {
			start.view = {};
			start.view[axis] = 1;
			mesh.verts[1] = start.view;
			brush.strokeInit({&mesh}, start, undo);
			end.origin = start.origin - start.view * 10;
			update();
			CHECK(mesh.verts[1][axis] == Catch::Approx(nifly::EPSILON).margin(1e-6f));
		}
	}
	SECTION("A drag through the pivot preserves the last valid rotation and resumes") {
		brush.SetXFormType(1);
		brush.strokeInit({&mesh}, start, undo);
		end.origin = {1, 1, 0};
		update();
		const auto last = mesh.verts[1];
		REQUIRE(last.y == Catch::Approx(3.f / std::sqrt(2.f)));
		end.origin = start.center;
		update();
		CHECK(mesh.verts[1] == last);
		end.origin = {0, 1, 0};
		update();
		CHECK(mesh.verts[1].y == Catch::Approx(3));
	}
}

TEST_CASE("Aligned gizmos near either X pole restore the exact stroke start", "[GizmoOrigins]") {
	for (float x : {-1.f, 1.f}) {
		for (float y : {0.00099f, 0.00101f}) {
			const auto frame = FrameFromNormal({x, y, 0});
			CHECK(std::fabs(frame.x.dot(frame.z)) < 1e-7f);
			CHECK(frame.ToModel(frame.ToLocal({0, 10, 0})).DistanceTo({0, 10, 0}) < 3e-6f);
			Mesh mesh;
			mesh.nVerts = 1;
			mesh.verts = std::make_unique<Vector3[]>(1);
			const Vector3 original{0, 10, 0};
			mesh.verts[0] = original;
			TB_XForm brush;
			brush.setMirror(false);
			brush.SetFrame(frame, true);
			brush.SetXFormType(0);
			UndoStateProject undo;
			undo.usss.resize(1);
			TweakPickInfo start{}, end{};
			start.view = {1, 0, 0};
			end.origin = frame.x;
			brush.strokeInit({&mesh}, start, undo);
			brush.brushAction(&mesh, end, nullptr, 0, undo.usss[0]);
			REQUIRE(mesh.verts[0].DistanceTo(original) > 0.1f);
			brush.brushAction(&mesh, start, nullptr, 0, undo.usss[0]);
			CHECK((mesh.verts[0] - original).IsZero());
			CHECK((undo.usss[0].pointEndState.at(0) - original).IsZero());
		}
	}
}

TEST_CASE("Individual origins freeze ownership per mesh and release it between strokes", "[GizmoOrigins]") {
	Mesh a, b;
	b.SetXformMeshToModel({{3, 0, 0}, {}, 2});
	const std::vector<Mesh*> meshes{&a, &b};
	for (Mesh* mesh : meshes) {
		mesh->nVerts = 1;
		mesh->verts = std::make_unique<Vector3[]>(1);
		mesh->mask = std::make_unique<float[]>(1);
	}
	a.mask[0] = 0.5f;
	TB_XForm brush;
	brush.setMirror(false);
	brush.SetXFormType(2);
	TweakPickInfo start{}, drag{};
	start.view = {1, 0, 0};
	for (int side : {-1, 1}) {
		// The first vertex ties on both radius boundaries. The second is outside.
		REQUIRE(brush.ConfigureIndividualOrigins({{{float(side), 0, 0}, 1}, {{float(-side), 0, 0}, 1}}, 0));
		UndoStateProject undo;
		undo.usss.resize(2);
		brush.strokeInit(meshes, start, undo);
		for (float dx : {10.f, 20.f, 0.f}) {
			drag.origin = {dx, 0, 0};
			for (size_t i = 0; i < meshes.size(); ++i)
				brush.brushAction(meshes[i], drag, nullptr, 0, undo.usss[i]);
			CHECK(a.verts[0].x == Catch::Approx(-side * dx / 20));
			CHECK(b.verts[0].IsZero());
			CHECK(undo.usss[0].pointEndState.at(0) == a.verts[0]);
		}
		for (size_t i = 0; i < meshes.size(); ++i)
			brush.strokeEnd(meshes[i], undo.usss[i]);
	}
}

TEST_CASE("Anchor normals use each incident face once and follow the live mesh", "[GizmoOrigins]") {
	Mesh mesh;
	mesh.nVerts = 5;
	mesh.verts.reset(new Vector3[5]{{}, {1, 0, 0}, {0, 1, 0}, {0, 0, 2}, {1, 1, 0}});
	mesh.nTris = 3;
	mesh.tris.reset(new Triangle[3]{{0, 1, 2}, {2, 1, 4}, {2, 3, 0}});
	CHECK(mesh.LiveVertexNormal(0) == Vector3(2, 0, 1));
	mesh.verts[3].z = -3;
	CHECK(mesh.LiveVertexNormal(0) == Vector3(-3, 0, 1));
	CHECK(mesh.LiveVertexNormal(mesh.nVerts).IsZero());
}

TEST_CASE("Mirrored gizmo transforms use model space across differently transformed meshes", "[GizmoOrigins]") {
	const std::vector<Vector3> modelPoints{{2, 0, 0}, {-2, 0, 0}};
	Mesh a, b;
	b.SetXformMeshToModel({{1, 2, 0}, nifly::RotVecToMat({0.2f, 0.8f, -1.0f}), 1.25f});
	const std::vector<Mesh*> meshes{&a, &b};
	for (Mesh* mesh : meshes) {
		mesh->nVerts = static_cast<int>(modelPoints.size());
		mesh->verts = std::make_unique<Vector3[]>(modelPoints.size());
		mesh->mask = std::make_unique<float[]>(modelPoints.size());
		for (size_t i = 0; i < modelPoints.size(); ++i) {
			mesh->verts[i] = mesh->TransformPosModelToMesh(modelPoints[i]);
			mesh->mask[i] = 0.0f;
		}
	}

	auto checkTransform = [&](int type, const Vector3& dragOrigin, const Vector3& expectedRight, const Vector3& expectedLeft) {
		for (Mesh* mesh : meshes)
			for (size_t i = 0; i < modelPoints.size(); ++i)
				mesh->verts[i] = mesh->TransformPosModelToMesh(modelPoints[i]);

		TB_XForm brush;
		brush.setMirror(true);
		brush.SetMirrorPlaneX(0.0f);
		brush.SetXFormType(type);

		TweakPickInfo start{};
		start.origin = {1, 0, 0};
		start.center = {0, 0, 0};
		start.normal = {0, 0, 1};
		start.view = {1, 0, 0};

		UndoStateProject undo;
		undo.usss.resize(meshes.size());
		brush.strokeInit(meshes, start, undo);

		TweakPickInfo drag = start;
		drag.origin = dragOrigin;
		for (size_t i = 0; i < meshes.size(); ++i)
			brush.brushAction(meshes[i], drag, nullptr, 0, undo.usss[i]);

		for (Mesh* mesh : meshes) {
			const Vector3 right = mesh->TransformPosMeshToModel(mesh->verts[0]);
			const Vector3 left = mesh->TransformPosMeshToModel(mesh->verts[1]);
			CHECK(right.x == Catch::Approx(expectedRight.x).margin(1e-5f));
			CHECK(right.y == Catch::Approx(expectedRight.y).margin(1e-5f));
			CHECK(right.z == Catch::Approx(expectedRight.z).margin(1e-5f));
			CHECK(left.x == Catch::Approx(expectedLeft.x).margin(1e-5f));
			CHECK(left.y == Catch::Approx(expectedLeft.y).margin(1e-5f));
			CHECK(left.z == Catch::Approx(expectedLeft.z).margin(1e-5f));
		}

		for (size_t i = 0; i < meshes.size(); ++i)
			brush.strokeEnd(meshes[i], undo.usss[i]);
	};

	// A mirrored translation must be identical in model space for both meshes.
	checkTransform(0, {2, 0, 0}, {3, 0, 0}, {-3, 0, 0});

	// A 45-degree rotation must preserve the X-mirrored relationship.
	const float c = std::sqrt(0.5f);
	checkTransform(1, {c, c, 0}, {std::sqrt(2.0f), std::sqrt(2.0f), 0}, {-std::sqrt(2.0f), std::sqrt(2.0f), 0});
}

TEST_CASE("Mirrored individual origins apply symmetric transforms across differently transformed meshes", "[GizmoOrigins]") {
	const std::vector<Vector3> modelPoints{{2, 1, 0}, {-2, 1, 0}};
	Mesh a, b;
	b.SetXformMeshToModel({{1, 2, 0}, nifly::RotVecToMat({0.2f, 0.8f, -1.0f}), 1.25f});
	const std::vector<Mesh*> meshes{&a, &b};
	for (Mesh* mesh : meshes) {
		mesh->nVerts = static_cast<int>(modelPoints.size());
		mesh->verts = std::make_unique<Vector3[]>(modelPoints.size());
		mesh->mask = std::make_unique<float[]>(modelPoints.size());
		for (size_t i = 0; i < modelPoints.size(); ++i) {
			mesh->verts[i] = mesh->TransformPosModelToMesh(modelPoints[i]);
			mesh->mask[i] = 0.0f;
		}
	}

	const std::vector<TweakBrushInfluenceOrigin> twoOrigins{{{-2, 0, 0}, 2, {}}, {{2, 0, 0}, 2, {}}};
	const std::vector<TweakBrushInfluenceOrigin> oneOrigin{{{2, 0, 0}, 2, {}}};
	auto checkTransform = [&](int type,
							  const Vector3& pickCenter,
							  const Vector3& startOrigin,
							  const Vector3& dragOrigin,
							  const Vector3& expectedRight,
							  const Vector3& expectedLeft,
							  const std::vector<TweakBrushInfluenceOrigin>& origins,
							  int selected) {
		for (Mesh* mesh : meshes)
			for (size_t i = 0; i < modelPoints.size(); ++i)
				mesh->verts[i] = mesh->TransformPosModelToMesh(modelPoints[i]);

		TB_XForm brush;
		brush.setMirror(true);
		brush.SetXFormType(type);
		REQUIRE(brush.ConfigureIndividualOrigins(origins, selected));

		TweakPickInfo start{};
		start.origin = startOrigin;
		start.center = pickCenter;
		start.normal = {0, 0, 1};
		start.view = {1, 0, 0};

		UndoStateProject undo;
		undo.usss.resize(meshes.size());
		brush.strokeInit(meshes, start, undo);

		TweakPickInfo drag = start;
		drag.origin = dragOrigin;
		for (size_t i = 0; i < meshes.size(); ++i)
			brush.brushAction(meshes[i], drag, nullptr, 0, undo.usss[i]);

		for (Mesh* mesh : meshes) {
			const Vector3 right = mesh->TransformPosMeshToModel(mesh->verts[0]);
			const Vector3 left = mesh->TransformPosMeshToModel(mesh->verts[1]);
			CHECK(right.x == Catch::Approx(expectedRight.x).margin(1e-5f));
			CHECK(right.y == Catch::Approx(expectedRight.y).margin(1e-5f));
			CHECK(right.z == Catch::Approx(expectedRight.z).margin(1e-5f));
			CHECK(left.x == Catch::Approx(expectedLeft.x).margin(1e-5f));
			CHECK(left.y == Catch::Approx(expectedLeft.y).margin(1e-5f));
			CHECK(left.z == Catch::Approx(expectedLeft.z).margin(1e-5f));
		}

		for (size_t i = 0; i < meshes.size(); ++i)
			brush.strokeEnd(meshes[i], undo.usss[i]);
	};

	// Two explicit anchors assign the opposite region to a mirrored frame.
	checkTransform(0, {0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 1, 0}, {-3, 1, 0}, twoOrigins, 1);

	const float c = std::sqrt(0.5f);
	checkTransform(1, {0, 0, 0}, {1, 0, 0}, {c, c, 0}, {2 - c, c, 0}, {-2 + c, c, 0}, twoOrigins, 1);

	// A single right-side anchor must create a reflected left-side region.
	checkTransform(0, {2, 0, 0}, {3, 0, 0}, {4, 0, 0}, {3, 1, 0}, {-3, 1, 0}, oneOrigin, 0);
	checkTransform(1, {2, 0, 0}, {3, 0, 0}, {2 + c, c, 0}, {2 - c, c, 0}, {-2 + c, c, 0}, oneOrigin, 0);
}
