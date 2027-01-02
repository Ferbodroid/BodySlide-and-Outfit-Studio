#include "OutfitProjectFixture.h"
#include "outfitstudio/ShrinkwrapInteraction.h"

#include <catch2/catch_approx.hpp>

using namespace ProjectTest;

TEST_CASE("Shrinkwrap attachments transfer only the active slider and leave existing edits available to undo", "[OutfitProject][shrinkwrap]") {
	using namespace AdaptiveShrinkwrap;
	ProjectFixture f;
	auto& project = f.project;
	project.AddEmptySlider("Other");
	REQUIRE(f.ops.SetSliderDeltas(f.skirt, "Other", {{0, {1, 0, 0}}}, false).ok);
	REQUIRE(f.ops.SetSliderDeltas(f.skirt, "Grow", {{0, {0, 0, .2f}}}, false).ok);
	project.SliderValue("Other") = .75f;
	project.SliderValue("Grow") = .5f;
	f.editor.bEditSlider = true;
	f.editor.activeSlider = "Grow";
	UndoStateProject step;
	REQUIRE(SliderTarget(project, f.editor, f.skirt, step));
	auto source = f.host.GetShapeMesh("Skirt");
	auto reference = f.host.GetShapeMesh("Body");
	REQUIRE(source);
	REQUIRE(reference);
	auto refresh = [&](Mesh& mesh, NiShape* shape) {
		Points live;
		project.GetLiveVerts(shape, live);
		REQUIRE(live.size() == size_t(mesh.nVerts));
		for (size_t i = 0; i < live.size(); ++i)
			mesh.verts[i] = Mesh::TransformPosNifToMesh(live[i]);
	};
	refresh(*source, f.skirt);
	refresh(*reference, f.body);
	auto visible = ReadMesh(*source, 1), surface = ReadReference(*reference, 2);
	Session session;
	REQUIRE(session.Place({}, visible.vertices));
	auto& region = session.regions.emplace_back();
	for (size_t i = 0; i < visible.vertices.size(); ++i)
		region.indices.push_back(i);
	SECTION("Follow") {}
	SECTION("Rigid") { region.rigid = true; }
	AttachmentPose pose;
	REQUIRE(pose.Bind(session.cage.Rest(), region, 10, surface, project, *reference, *source, step));
	REQUIRE(session.Evaluate(Preview::Attached, 0, surface, nullptr, {}));
	Points before, other, bodyDiff, base;
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", before).ok);
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Other", other).ok);
	REQUIRE(f.ops.GetSliderDeltas(f.body, "Grow", bodyDiff).ok);
	project.GetWorkNif()->GetVertsForShape(f.skirt, base);
	for (size_t i = 0; i < visible.vertices.size(); ++i) {
		auto expected = Mesh::TransformPosNifToMesh(base[i] + other[i] * .75f + bodyDiff.front() * .5f);
		CHECK(session.Result()[i].DistanceTo(source->xformMeshToModel.ApplyTransform(expected)) < 1e-5f);
	}
	REQUIRE(session.Changes(*source, visible.faces, step.usss.emplace_back()));
	for (bool undo : {false, true, false}) {
		f.ops.ApplyShapeEdits(step, undo);
		Points current;
		project.GetWorkNif()->GetVertsForShape(f.skirt, current);
		CHECK(current == base);
		REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Other", current).ok);
		CHECK(current == other);
		REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", current).ok);
		for (size_t i = 0; i < current.size(); ++i)
			CHECK(current[i].DistanceTo(undo ? before[i] : bodyDiff.front()) < .0001f);
	}
}

TEST_CASE("Shrinkwrap rebinds separate slider references atomically", "[OutfitProject][shrinkwrap]") {
	using namespace AdaptiveShrinkwrap;
	ProjectFixture f;
	auto& project = f.project;
	REQUIRE(project.ImportNIF(WriteGridNif(f.folder.path, "Trim.nif", "Trim", 8, .25f), false) == 0);
	auto trim = project.GetWorkNif()->FindBlockByName<NiShape>("Trim");
	REQUIRE(trim);
	TargetDataDiffs deltas;
	for (uint16_t i = 0; i < trim->GetNumVertices(); ++i)
		deltas[i] = {0, 0, -2};
	project.SetSliderFromDiff("Grow", trim, deltas);
	project.SliderValue("Grow") = .5f;
	f.editor.activeSlider = "Grow";
	f.editor.bEditSlider = true;
	UndoStateProject edit;
	REQUIRE(SliderTarget(project, f.editor, f.skirt, edit));
	f.host.BuildMeshes();
	for (auto shape : {trim, f.body}) {
		auto mesh = f.host.GetShapeMesh(shape->name.get());
		REQUIRE(mesh);
		Points live;
		project.GetLiveVerts(shape, live);
		REQUIRE(live.size() == size_t(mesh->nVerts));
		for (size_t i = 0; i < live.size(); ++i)
			mesh->verts[i] = Mesh::TransformPosNifToMesh(live[i]);
	}
	auto lookup = [&](const std::string& name) {
		return std::make_pair(f.host.GetShapeMesh(name), name == "Trim" ? 2 : 3);
	};
	auto source = f.host.GetShapeMesh("Skirt");
	REQUIRE(source);
	auto points = ReadMesh(*source, 1).vertices;
	Session s;
	REQUIRE(s.Place({}, points));
	RegionSettings a, b, c;
	a.reference = "Trim";
	a.indices = {0, 1};
	b.reference = "Body";
	b.indices = {2, 3};
	c.reference = "Trim";
	c.indices = {4, 5};
	auto bind = [&](std::vector<RegionSettings> items) {
		return BindAttachments(items, s.regions, points, project, *source, edit, lookup);
	};
	REQUIRE(bind({a, b, c}));
	CHECK(s.regions[0].surface == s.regions[2].surface);
	CHECK(s.regions[0].surface != s.regions[1].surface);
	REQUIRE(s.Evaluate(Preview::Attached, 0, {}, nullptr, {}));
	auto expected = s.Result();
	for (size_t i = 0; i < points.size(); ++i) {
		auto dz = i >= 6 ? 0.f : i == 2 || i == 3 ? .5f : -1.f;
		auto delta = source->xformMeshToModel.ApplyTransformToDiff(Mesh::TransformDiffNifToMesh({0, 0, dz}));
		CHECK(expected[i].DistanceTo(points[i] + delta) < 1e-5f);
	}
	REQUIRE(bind({b, c, a}));
	REQUIRE(s.Evaluate(Preview::Attached, 0, {}, nullptr, {}));
	CHECK(s.Result() == expected);
	// A nearest hit alone is insufficient for a rigid fit. A failed change
	// must leave the old references and their preview intact.
	b.rigid = true;
	CHECK_FALSE(bind({a, b, c}));
	REQUIRE(s.Evaluate(Preview::Attached, 0, {}, nullptr, {}));
	CHECK(s.Result() == expected);
	b.rigid = false;
	b.reference = "Missing";
	CHECK_FALSE(bind({a, b, c}));
	REQUIRE(s.Evaluate(Preview::Attached, 0, {}, nullptr, {}));
	CHECK(s.Result() == expected);
}

TEST_CASE("Shrinkwrap applies only the active slider at its displayed scale", "[OutfitProject][shrinkwrap]") {
	using namespace AdaptiveShrinkwrap;
	ProjectFixture f;
	auto& project = f.project;
	project.AddEmptySlider("Other");
	REQUIRE(f.ops.SetSliderDeltas(f.skirt, "Grow", {{0, {0, 0, 1}}}, false).ok);
	REQUIRE(f.ops.SetSliderDeltas(f.skirt, "Other", {{0, {1, 0, 0}}}, false).ok);
	project.SliderValue("Other") = .75f;
	project.SliderValue("Grow") = .5f;
	f.editor.activeSlider = "Grow";
	UndoStateProject step;
	CHECK_FALSE(SliderTarget(project, f.editor, f.skirt, step));
	f.editor.bEditSlider = true;
	CHECK_FALSE(SliderTarget(project, f.editor, f.body, step));
	project.SliderValue("Grow") = 0;
	CHECK_FALSE(SliderTarget(project, f.editor, f.skirt, step));
	project.SliderValue("Grow") = .5f;
	project.SliderShow("Grow") = false;
	CHECK_FALSE(SliderTarget(project, f.editor, f.skirt, step));
	project.SliderShow("Grow") = true;
	REQUIRE(SliderTarget(project, f.editor, f.skirt, step));
	CHECK(step.sliderName == "Grow");
	CHECK(step.sliderscale == .5f);

	auto mesh = f.host.GetShapeMesh("Skirt");
	REQUIRE(mesh);
	SECTION("Original transform") {}
	SECTION("Translated, rotated and scaled") {
		mesh->SetXformMeshToModel({{2, 3, 4}, Matrix3(0, -1, 0, 1, 0, 0, 0, 0, 1), 2});
	}
	Points base, live, grow, other;
	project.GetWorkNif()->GetVertsForShape(f.skirt, base);
	project.GetLiveVerts(f.skirt, live);
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", grow).ok);
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Other", other).ok);
	REQUIRE(live.size() == size_t(mesh->nVerts));
	for (int i = 0; i < mesh->nVerts; i++)
		mesh->verts[i] = Mesh::TransformPosNifToMesh(live[i]);
	auto original = ReadMesh(*mesh, 1);
	Session session;
	Grid grid;
	grid.center = original.vertices.front();
	grid.dimensions = {10, 10, 10};
	REQUIRE(session.Place(grid, original.vertices));
	REQUIRE(session.cage.Edit({0, 1, 2, 3, 4, 5, 6, 7}, {.125f, 0, .25f}));
	REQUIRE(session.Evaluate(Preview::Cage, 1, {}, nullptr, {}));
	auto verify = [&](bool changed) {
		Points current, data;
		project.GetWorkNif()->GetVertsForShape(f.skirt, current);
		CHECK(current == base);
		REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Other", data).ok);
		CHECK(data == other);
		REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", data).ok);
		project.GetLiveVerts(f.skirt, current);
		REQUIRE(data.size() == grow.size());
		REQUIRE(current.size() == live.size());
		for (size_t i = 0; i < live.size(); i++) {
			Vector3 delta;
			if (changed)
				delta = Mesh::TransformDiffMeshToNif(mesh->xformModelToMesh.ApplyTransformToDiff(session.Result()[i] - original.vertices[i]));
			CHECK((current[i] - live[i] - delta).length() < .0001f);
			CHECK((data[i] - grow[i] - delta * 2).length() < .0001f);
		}
	};
	REQUIRE(session.Result() != original.vertices);
	verify(false); // Cancel discards the session here.
	REQUIRE(session.Changes(*mesh, original.faces, step.usss.emplace_back()));
	f.ops.ApplyShapeEdits(step, false);
	REQUIRE_FALSE(step.usss.front().restDiffs.empty());
	verify(true);
	f.ops.ApplyShapeEdits(step, true);
	verify(false);
	f.ops.ApplyShapeEdits(step, false);
	verify(true);
}
