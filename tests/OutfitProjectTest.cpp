#include "components/AddOnSliders.h"
#include "components/ClippingFixer.h"
#include "components/MaskOps.h"
#include "components/MeshAnalysis.h"
#include "components/SliderSetIndex.h"
#include "components/TweakBrush.h"
#include "outfitstudio/ShrinkwrapInteraction.h"
#include "project/BrushStrokeController.h"
#include "project/OutfitProject.h"
#include "project/ProjectOperations.h"
#include "utils/ConfigurationManager.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <cmath>

#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <sstream>
#include <tuple>

using nifly::NifFile;
using nifly::NiShape;
using nifly::Triangle;
using nifly::Vector2;
using nifly::Vector3;

namespace {
// Flat grid in the XY plane at height z, (n + 1) x (n + 1) vertices spanning 0 to size
void MakeGrid(int n, float size, float z, std::vector<Vector3>& verts, std::vector<Triangle>& tris, std::vector<Vector2>& uvs) {
	verts.clear();
	tris.clear();
	uvs.clear();
	for (int y = 0; y <= n; y++) {
		for (int x = 0; x <= n; x++) {
			verts.emplace_back(x * size / n, y * size / n, z);
			uvs.emplace_back(static_cast<float>(x) / n, static_cast<float>(y) / n);
		}
	}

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

// Folder of its own for each fixture, so test processes running at the same time don't share files
struct TempFolder {
	std::filesystem::path path;

	TempFolder() {
		std::random_device random;
		path = std::filesystem::temp_directory_path() / ("BSOSTests-" + std::to_string(random()));
		std::filesystem::create_directories(path);
	}

	~TempFolder() {
		std::error_code error;
		std::filesystem::remove_all(path, error);
	}
};

// Sets the target game for the lifetime of a fixture, also when its setup fails part way
struct TargetGameScope {
	int previous = 0;

	explicit TargetGameScope(TargetGame game) {
		previous = Config.GetIntValue("TargetGame");
		Config.SetValue("TargetGame", static_cast<int>(game));
	}

	~TargetGameScope() { Config.SetValue("TargetGame", previous); }
};

// Points the project path at a folder for the lifetime of a fixture
struct ProjectPathScope {
	std::string previousProjectPath;
	std::string previousAppDir;

	explicit ProjectPathScope(const std::filesystem::path& path) {
		previousProjectPath = Config["ProjectPath"];
		previousAppDir = Config["AppDir"];
		Config.SetValue("ProjectPath", path.u8string());
		Config.SetValue("AppDir", path.u8string());
		std::filesystem::create_directories(path / "SliderSets");
		std::filesystem::create_directories(path / "ShapeData");
	}

	~ProjectPathScope() {
		Config.SetValue("ProjectPath", previousProjectPath);
		Config.SetValue("AppDir", previousAppDir);
	}
};

std::string WriteGridNif(const std::filesystem::path& dir, const std::string& fileName, const std::string& shapeName, int n, float z) {
	std::vector<Vector3> verts;
	std::vector<Triangle> tris;
	std::vector<Vector2> uvs;
	MakeGrid(n, 10.0f, z, verts, tris, uvs);

	NifFile nif;
	nif.Create(nifly::NiVersion::getSSE());
	nif.CreateShapeFromData(shapeName, &verts, &tris, &uvs);

	auto path = dir / fileName;
	REQUIRE(nif.Save(path) == 0);
	return path.string();
}

// Unattended host that keeps a CPU mesh per shape, the way the window keeps its GL meshes
class MeshHost : public NonInteractiveHost {
public:
	OutfitProject* project = nullptr;
	std::map<std::string, std::unique_ptr<Mesh>> meshes;

	Mesh* GetShapeMesh(const std::string& shapeName) override {
		auto it = meshes.find(shapeName);
		return it != meshes.end() ? it->second.get() : nullptr;
	}

	void BuildMeshes() {
		meshes.clear();
		for (auto& name : project->GetWorkNif()->GetShapeNames())
			meshes[name] = Mesh::CreateFromShape(project->GetWorkNif(), name);
	}
};

// A body grid with a "Grow" slider that lifts it by 1 and two bones weighted along X,
// and a coarser skirt grid half a unit above it.
struct ProjectFixture {
	TargetGameScope targetGame{SKYRIMSE};
	TempFolder folder;
	AnimSkeleton skeleton;
	MeshHost host;
	OutfitProject project{skeleton, &host, false};
	EditorState editor;
	ProjectOperations ops{project, editor};
	NiShape* body = nullptr;
	NiShape* skirt = nullptr;

	explicit ProjectFixture(float skirtHeight = 0.5f) {
		host.project = &project;

		REQUIRE(project.LoadReferenceNif(WriteGridNif(folder.path, "Body.nif", "Body", 10, 0.0f), "Body") == 0);
		REQUIRE(project.ImportNIF(WriteGridNif(folder.path, "Skirt.nif", "Skirt", 6, skirtHeight), false) == 0);
		body = project.GetWorkNif()->FindBlockByName<NiShape>("Body");
		skirt = project.GetWorkNif()->FindBlockByName<NiShape>("Skirt");
		REQUIRE(body);
		REQUIRE(skirt);
		REQUIRE(project.IsBaseShape(body));

		project.AddEmptySlider("Grow");
		TargetDataDiffs grow;
		for (uint16_t i = 0; i < body->GetNumVertices(); i++)
			grow[i] = Vector3(0.0f, 0.0f, 1.0f);
		project.SetSliderFromDiff("Grow", body, grow);

		project.CreateSkinning(body);
		project.CreateSkinning(skirt);
		project.AddCustomBoneRef("BoneLeft", "", nifly::MatTransform());
		project.AddCustomBoneRef("BoneRight", "", nifly::MatTransform());

		std::vector<Vector3> verts;
		project.GetWorkNif()->GetVertsForShape(body, verts);
		std::unordered_map<uint16_t, float> left, right;
		for (uint16_t i = 0; i < verts.size(); i++) {
			right[i] = verts[i].x / 10.0f;
			left[i] = 1.0f - right[i];
		}
		project.GetWorkAnim()->SetWeights("Body", "BoneLeft", left);
		project.GetWorkAnim()->SetWeights("Body", "BoneRight", right);

		host.BuildMeshes();
	}

	void AddBreastWeights() {
		project.AddCustomBoneRef("L Breast01", "", nifly::MatTransform());
		std::unordered_map<uint16_t, float> weights;
		for (uint16_t i = 0; i < body->GetNumVertices(); ++i)
			weights[i] = 1.f;
		project.GetWorkAnim()->SetWeights("Body", "L Breast01", weights);
	}

	// What the window does with the refresh flags, as far as the meshes are concerned
	void ApplyRefresh(RefreshFlags flags) {
		if (HasRefresh(flags, RefreshFlags::Meshes))
			host.BuildMeshes();
	}

	float Weight(NiShape* shape, const std::string& bone, uint16_t vertex) {
		auto weights = project.GetWorkAnim()->GetWeightsPtr(shape->name.get(), bone);
		if (!weights)
			return 0.0f;
		auto it = weights->find(vertex);
		return it != weights->end() ? it->second : 0.0f;
	}
};
} // namespace

TEST_CASE("Unchecked sliders don't move the shapes", "[OutfitProject]") {
	ProjectFixture f;
	REQUIRE(f.ops.SetSliderValues({{"Grow", 1.0f}}).ok);

	std::vector<Vector3> verts;
	f.project.GetMorphedVerts(f.body, verts);
	CHECK(verts[0].z == Catch::Approx(1.0f));

	REQUIRE(f.ops.SetSlidersChecked({{"Grow", false}}).ok);
	CHECK_FALSE(f.project.SliderShow("Grow"));
	f.project.GetMorphedVerts(f.body, verts);
	CHECK(verts[0].z == Catch::Approx(0.0f));

	// An unknown slider fails without changing the others
	CHECK_FALSE(f.ops.SetSlidersChecked({{"Grow", true}, {"Missing", true}}).ok);
	CHECK_FALSE(f.project.SliderShow("Grow"));

	// The slider in edit mode stays checked
	REQUIRE(f.ops.SetSlidersChecked({{"Grow", true}}).ok);
	f.editor.activeSlider = "Grow";
	f.editor.bEditSlider = true;
	CHECK_FALSE(f.ops.SetSlidersChecked({{"Grow", false}}).ok);
	CHECK(f.project.SliderShow("Grow"));
}

TEST_CASE("Meshes are built from shapes without GL", "[OutfitProject]") {
	ProjectFixture f;

	Mesh* m = f.host.GetShapeMesh("Skirt");
	REQUIRE(m);
	CHECK(m->nVerts == 49);
	CHECK(m->nTris == 72);
	CHECK_FALSE(m->HasBuffers());
	CHECK(m->bvh);
}

TEST_CASE("Conforming carries the reference morph over to the outfit", "[OutfitProject]") {
	ProjectFixture f;

	OpResult result = f.ops.ConformSliders({f.skirt}, ConformOptions());
	REQUIRE(result.ok);

	std::vector<Vector3> deltas;
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", deltas).ok);
	REQUIRE(deltas.size() == f.skirt->GetNumVertices());
	for (auto& d : deltas) {
		CHECK(d.x == Catch::Approx(0.0f).margin(1e-4));
		CHECK(d.y == Catch::Approx(0.0f).margin(1e-4));
		CHECK(d.z == Catch::Approx(1.0f).margin(1e-4));
	}
}

TEST_CASE("Bone weights are copied from the reference to unmasked vertices", "[OutfitProject]") {
	ProjectFixture f;

	// Mask the first row of the skirt, it keeps having no weights
	Mesh* m = f.host.GetShapeMesh("Skirt");
	REQUIRE(m);
	std::vector<float> mask(m->nVerts, 0.0f);
	for (int i = 0; i <= 6; i++)
		mask[i] = 1.0f;
	REQUIRE(MaskOps::SetMask(*m, mask));

	UndoStateProject usp;
	REQUIRE(f.ops.CopyBoneWeights({f.skirt}, BoneWeightCopyOptions(), usp).ok);

	std::vector<Vector3> verts;
	f.project.GetWorkNif()->GetVertsForShape(f.skirt, verts);
	for (uint16_t i = 0; i < verts.size(); i++) {
		float left = f.Weight(f.skirt, "BoneLeft", i);
		float right = f.Weight(f.skirt, "BoneRight", i);
		if (i <= 6) {
			CHECK(left == 0.0f);
			CHECK(right == 0.0f);
			continue;
		}

		CHECK(left + right == Catch::Approx(1.0f).margin(1e-3));
		// The weights follow the reference across the grid, smoothed by the proximity blend
		CHECK(right == Catch::Approx(verts[i].x / 10.0f).margin(0.15));
	}
}

TEST_CASE("Weight copies can keep the weights of bones they don't copy", "[OutfitProject]") {
	ProjectFixture f;

	// A physics chain bone only the skirt has
	f.project.AddCustomBoneRef("Chain", "", nifly::MatTransform());
	f.project.GetWorkAnim()->RemoveShapeBone("Body", "Chain");
	std::unordered_map<uint16_t, float> chain{{10, 0.4f}, {20, 1.0f}};
	f.project.GetWorkAnim()->SetWeights("Skirt", "Chain", chain);

	BoneWeightCopyOptions options;
	options.keepOtherBones = GENERATE(false, true);
	UndoStateProject usp;
	std::map<std::string, BoneWeightCopyReport> reports;
	REQUIRE(f.ops.CopyBoneWeights({f.skirt}, options, usp, &reports).ok);

	if (options.keepOtherBones) {
		CHECK(reports["Skirt"].keptBones == std::vector<std::string>{"Chain"});
		CHECK(f.Weight(f.skirt, "Chain", 10) == Catch::Approx(0.4f));
		CHECK(f.Weight(f.skirt, "Chain", 20) == Catch::Approx(1.0f));
		// The copied bones share what's left
		CHECK(f.Weight(f.skirt, "BoneLeft", 10) + f.Weight(f.skirt, "BoneRight", 10) == Catch::Approx(0.6f).margin(1e-3));
		CHECK(f.Weight(f.skirt, "BoneLeft", 20) + f.Weight(f.skirt, "BoneRight", 20) == Catch::Approx(0.0f).margin(1e-3));
	}
	else {
		// Like the window: the copied bones take the vertices over
		CHECK(reports["Skirt"].keptBones.empty());
		CHECK(f.Weight(f.skirt, "Chain", 10) == 0.0f);
		CHECK(f.Weight(f.skirt, "Chain", 20) == 0.0f);
		CHECK(f.Weight(f.skirt, "BoneLeft", 20) + f.Weight(f.skirt, "BoneRight", 20) == Catch::Approx(1.0f).margin(1e-3));
	}
}

TEST_CASE("Weight copies don't keep reference bones they leave out", "[OutfitProject]") {
	ProjectFixture f;

	// The skirt is all on BoneRight, which the copy leaves out like an excluded bone
	std::unordered_map<uint16_t, float> right;
	for (uint16_t i = 0; i < f.skirt->GetNumVertices(); i++)
		right[i] = 1.0f;
	f.project.GetWorkAnim()->SetWeights("Skirt", "BoneRight", right);

	BoneWeightCopyOptions options;
	options.keepOtherBones = true;
	options.selectedBones = {"BoneLeft"};
	UndoStateProject usp;
	std::map<std::string, BoneWeightCopyReport> reports;
	REQUIRE(f.ops.CopyBoneWeights({f.skirt}, options, usp, &reports).ok);

	CHECK(reports["Skirt"].keptBones.empty());
	// The left edge of the skirt is all BoneLeft on the body, so BoneRight gives way there
	CHECK(f.Weight(f.skirt, "BoneLeft", 0) > 0.9f);
	CHECK(f.Weight(f.skirt, "BoneRight", 0) < 0.1f);
}

TEST_CASE("Undoing a shape delete brings back the weights edited since loading", "[OutfitProject]") {
	ProjectFixture f;

	// The skirt's bones were added in the editor, the NIF still has none
	f.project.GetWorkAnim()->RemoveShapeBone("Skirt", "BoneLeft");
	std::unordered_map<uint16_t, float> right{{0, 1.0f}, {5, 0.5f}};
	f.project.GetWorkAnim()->SetWeights("Skirt", "BoneRight", right);
	const auto bones = f.project.GetWorkAnim()->shapeBones["Skirt"];
	REQUIRE(bones == std::vector<std::string>{"BoneRight"});

	auto& skeleton = f.skeleton;
	const int rightRefs = skeleton.GetBoneRefCount("BoneRight");
	const int leftRefs = skeleton.GetBoneRefCount("BoneLeft");

	UndoStateShapeDelete state;
	f.project.CaptureShapeDeleteState(f.skirt, state);
	f.project.DeleteShape(f.skirt);
	REQUIRE(f.project.GetWorkAnim()->shapeBones.count("Skirt") == 0);

	// Redo deletes it again and the next undo restores it from the same state
	for (int pass = 0; pass < 2; pass++) {
		NiShape* restored = f.project.RestoreDeletedShape(state);
		REQUIRE(restored);
		CHECK(f.project.GetWorkAnim()->shapeBones["Skirt"] == bones);
		CHECK(f.Weight(restored, "BoneRight", 0) == 1.0f);
		CHECK(f.Weight(restored, "BoneRight", 5) == 0.5f);
		CHECK(f.project.GetWorkAnim()->GetShapeBoneIndex("Skirt", "BoneRight") == 0);
		CHECK(skeleton.GetBoneRefCount("BoneRight") == rightRefs);
		CHECK(skeleton.GetBoneRefCount("BoneLeft") == leftRefs);

		if (pass == 0)
			f.project.DeleteShape(restored);
	}
}

TEST_CASE("Separated and restored shapes export the weights edited since loading", "[OutfitProject]") {
	auto game = GENERATE(SKYRIM, SKYRIMSE, FO4);
	CAPTURE(static_cast<int>(game));
	nifly::NiVersion version = game == SKYRIM ? nifly::NiVersion::getSK() : game == SKYRIMSE ? nifly::NiVersion::getSSE() : nifly::NiVersion::getFO4();

	TargetGameScope targetGame{game};
	TempFolder folder;
	AnimSkeleton skeleton;
	MeshHost host;
	OutfitProject project{skeleton, &host, false};
	host.project = &project;

	// An armor with the pauldron bone that its separated pauldrons still use
	{
		const std::vector<std::string> bones{"Pauldron", "Pelvis", "Thigh"};
		NifFile nif;
		nif.Create(version);
		const std::vector<Vector3> verts{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
		const std::vector<Triangle> tris{{0, 1, 2}};
		std::vector<int> ids;
		for (auto& bn : bones)
			ids.push_back(static_cast<int>(nif.GetBlockID(nif.AddNode(bn, nifly::MatTransform()))));
		auto armor = nif.CreateShapeFromData("Armor", &verts, &tris, nullptr);
		nif.CreateSkinning(armor);
		nif.SetShapeBoneIDList(armor, ids);
		auto pauldrons = nif.CreateShapeFromData("Pauldrons", &verts, &tris, nullptr);
		nif.CreateSkinning(pauldrons);
		std::vector<int> pauldronIds{ids[0]};
		nif.SetShapeBoneIDList(pauldrons, pauldronIds);
		REQUIRE(nif.Save(folder.path / "Armor.nif") == 0);
	}
	REQUIRE(project.ImportNIF((folder.path / "Armor.nif").string(), false) == 0);

	auto* anim = project.GetWorkAnim();
	std::unordered_map<uint16_t, float> none;
	std::unordered_map<uint16_t, float> all{{0, 1.0f}, {1, 1.0f}, {2, 1.0f}};
	std::unordered_map<uint16_t, float> pelvis{{0, 1.0f}, {2, 0.5f}};
	std::unordered_map<uint16_t, float> thigh{{1, 1.0f}, {2, 0.5f}};
	anim->SetWeights("Pauldrons", "Pauldron", all);
	anim->SetWeights("Armor", "Pauldron", none);
	anim->SetWeights("Armor", "Pelvis", pelvis);
	anim->SetWeights("Armor", "Thigh", thigh);
	// Deleting vertices or saving drops the bone the armor no longer uses
	anim->CleanupBones();
	REQUIRE(anim->shapeBones["Armor"] == std::vector<std::string>{"Pelvis", "Thigh"});

	// Separate the cuirass, delete it and undo that
	NiShape* cuirass = project.DuplicateShape(project.GetWorkNif()->FindBlockByName<NiShape>("Armor"), "Cuirass");
	REQUIRE(cuirass);
	UndoStateShapeDelete state;
	project.CaptureShapeDeleteState(cuirass, state);
	project.DeleteShape(cuirass);
	REQUIRE(project.RestoreDeletedShape(state));

	const auto exportPath = (folder.path / "Export.nif").string();
	REQUIRE(project.ExportNIF(exportPath, {}, true) == 0);
	NifFile exported;
	REQUIRE(exported.Load(exportPath) == 0);

	auto weightsOf = [&](NiShape* shape, const std::vector<std::string>& bones, const std::string& bone) {
		std::unordered_map<uint16_t, float> weights;
		auto it = std::find(bones.begin(), bones.end(), bone);
		if (it != bones.end())
			exported.GetShapeBoneWeights(shape, static_cast<int>(it - bones.begin()), weights);
		for (auto& w : weights)
			w.second = std::round(w.second * 100.0f) / 100.0f;
		return weights;
	};
	for (const std::string shapeName : {"Cuirass", "Armor"}) {
		CAPTURE(shapeName);
		auto shape = exported.FindBlockByName<NiShape>(shapeName);
		REQUIRE(shape);
		std::vector<std::string> bones;
		exported.GetShapeBoneList(shape, bones);
		CHECK(bones == std::vector<std::string>{"Pelvis", "Thigh"});
		CHECK(weightsOf(shape, bones, "Pelvis") == pelvis);
		CHECK(weightsOf(shape, bones, "Thigh") == thigh);
	}
	auto pauldrons = exported.FindBlockByName<NiShape>("Pauldrons");
	REQUIRE(pauldrons);
	std::vector<std::string> pauldronBones;
	exported.GetShapeBoneList(pauldrons, pauldronBones);
	CHECK(pauldronBones == std::vector<std::string>{"Pauldron"});
	CHECK(weightsOf(pauldrons, pauldronBones, "Pauldron") == all);
}

TEST_CASE("Weight copies only add the bones they may", "[OutfitProject]") {
	ProjectFixture f;
	f.project.GetWorkAnim()->RemoveShapeBone("Skirt", "BoneRight");

	BoneWeightCopyOptions options;
	options.mayAddBone = [](const std::string& shapeName, const std::string& bone) { return !(shapeName == "Skirt" && bone == "BoneRight"); };
	UndoStateProject usp;
	std::map<std::string, BoneWeightCopyReport> reports;
	REQUIRE(f.ops.CopyBoneWeights({f.skirt}, options, usp, &reports).ok);

	CHECK(reports["Skirt"].notAdded == std::vector<std::string>{"BoneRight"});
	const auto& bones = f.project.GetWorkAnim()->shapeBones["Skirt"];
	CHECK(std::find(bones.begin(), bones.end(), "BoneRight") == bones.end());
	CHECK(f.Weight(f.skirt, "BoneLeft", 0) > 0.9f);
}

TEST_CASE("Weight copies can keep parts on one bone rigid", "[OutfitProject]") {
	ProjectFixture f;

	// The whole skirt is one part, on BoneLeft
	std::unordered_map<uint16_t, float> left;
	for (uint16_t i = 0; i < f.skirt->GetNumVertices(); i++)
		left[i] = 1.0f;
	const bool rigid = GENERATE(true, false);
	if (!rigid)
		left[24] = 0.9f;
	f.project.GetWorkAnim()->SetWeights("Skirt", "BoneLeft", left);

	BoneWeightCopyOptions options;
	options.keepRigidParts = true;
	UndoStateProject usp;
	std::map<std::string, BoneWeightCopyReport> reports;
	REQUIRE(f.ops.CopyBoneWeights({f.skirt}, options, usp, &reports).ok);

	// The last skirt vertex sits at the right edge, where the body is all BoneRight
	const uint16_t corner = static_cast<uint16_t>(f.skirt->GetNumVertices() - 1);
	if (rigid) {
		REQUIRE(reports["Skirt"].rigidParts.size() == 1);
		CHECK(reports["Skirt"].rigidParts[0].first == f.skirt->GetNumVertices());
		CHECK(reports["Skirt"].rigidParts[0].second == "BoneLeft");
		CHECK(f.Weight(f.skirt, "BoneLeft", corner) == 1.0f);
	}
	else {
		CHECK(reports["Skirt"].rigidParts.empty());
		CHECK(f.Weight(f.skirt, "BoneRight", corner) > 0.5f);
	}
}

TEST_CASE("A snapshot brings back slider data, weights and masks", "[OutfitProject]") {
	ProjectFixture f;
	REQUIRE(f.ops.ConformSliders({f.skirt}, ConformOptions()).ok);

	std::vector<Vector3> before;
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", before).ok);

	Mesh* m = f.host.GetShapeMesh("Skirt");
	std::vector<float> mask(m->nVerts, 0.0f);
	mask[3] = 1.0f;
	REQUIRE(MaskOps::SetMask(*m, mask));

	auto snapshot = f.ops.CaptureSnapshot();
	REQUIRE(snapshot);

	REQUIRE(f.ops.ScaleSliderDeltas(f.skirt, "Grow", 3.0f).ok);
	UndoStateProject usp;
	REQUIRE(f.ops.CopyBoneWeights({f.skirt}, BoneWeightCopyOptions(), usp).ok);
	MaskOps::SetMask(*m, std::vector<float>(m->nVerts, 0.0f));
	REQUIRE(f.Weight(f.skirt, "BoneLeft", 0) > 0.0f);

	f.ops.RestoreSnapshot(*snapshot);
	f.skirt = f.project.GetWorkNif()->FindBlockByName<NiShape>("Skirt");
	REQUIRE(f.skirt);
	f.host.BuildMeshes();
	f.ops.RestoreMasks(*snapshot);

	std::vector<Vector3> after;
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", after).ok);
	REQUIRE(after.size() == before.size());
	for (size_t i = 0; i < after.size(); i++)
		CHECK(after[i].z == Catch::Approx(before[i].z));

	CHECK(f.Weight(f.skirt, "BoneLeft", 0) == 0.0f);

	m = f.host.GetShapeMesh("Skirt");
	REQUIRE(m);
	CHECK(m->mask[3] == 1.0f);
	CHECK(m->mask[4] == 0.0f);
}

TEST_CASE("Brush strokes run on meshes without input events", "[OutfitProject]") {
	ProjectFixture f;
	BrushStrokeController controller(f.project, f.editor);
	Mesh* m = f.host.GetShapeMesh("Skirt");
	REQUIRE(m);

	// Center of the skirt grid, and a corner far outside the brush
	const int center = 24;
	const int corner = 0;
	const bool masked = GENERATE(false, true);
	if (masked) {
		std::vector<float> mask(m->nVerts, 0.0f);
		mask[center] = 1.0f;
		REQUIRE(MaskOps::SetMask(*m, mask));
	}

	TB_Inflate inflate;
	inflate.setRadius(0.3f);
	inflate.setStrength(0.5f);

	TweakPickInfo pick = BrushStrokeController::PickAtVertex(m, center);
	controller.Begin({m}, &inflate, pick);
	REQUIRE(controller.IsActive());
	controller.Update(pick);
	f.ApplyRefresh(controller.End());
	CHECK_FALSE(controller.IsActive());
	CHECK(f.editor.undoHistory.GetCurState());

	std::vector<Vector3> verts;
	f.project.GetWorkNif()->GetVertsForShape(f.skirt, verts);
	CHECK(verts[corner].z == Catch::Approx(0.5f));
	if (masked)
		CHECK(verts[center].z == Catch::Approx(0.5f));
	else
		CHECK(std::fabs(verts[center].z - 0.5f) > 0.01f);
}

TEST_CASE("Smoothing a mask turns its border into a gradient", "[OutfitProject]") {
	ProjectFixture f;
	Mesh* m = f.host.GetShapeMesh("Skirt");
	REQUIRE(m);

	// Columns 0 to 2 of the 7 x 7 skirt grid are masked
	std::vector<float> mask(m->nVerts, 0.0f);
	for (int y = 0; y <= 6; y++)
		for (int x = 0; x <= 2; x++)
			mask[y * 7 + x] = 1.0f;
	REQUIRE(MaskOps::SetMask(*m, mask));

	MaskOps::ApplyChanges(*m, MaskOps::SmoothChanges(*m, 0.5f));

	const int row = 3 * 7;
	CHECK(m->mask[row + 0] == Catch::Approx(1.0f));
	CHECK(m->mask[row + 2] < 1.0f);
	CHECK(m->mask[row + 2] > 0.5f);
	CHECK(m->mask[row + 3] > 0.0f);
	CHECK(m->mask[row + 3] < 0.5f);
	CHECK(m->mask[row + 6] == Catch::Approx(0.0f));
}

TEST_CASE("Accumulated mask smoothing goes further than one stroke's target", "[OutfitProject]") {
	// Smooths a hard mask border on columns 2 and 3 of the 7 x 7 skirt grid, with dabs going back and forth across it
	auto smoothBorder = [](ProjectFixture& f, bool accumulate) -> std::vector<float> {
		Mesh* m = f.host.GetShapeMesh("Skirt");
		REQUIRE(m);

		std::vector<float> mask(m->nVerts, 0.0f);
		for (int y = 0; y <= 6; y++)
			for (int x = 0; x <= 2; x++)
				mask[y * 7 + x] = 1.0f;
		REQUIRE(MaskOps::SetMask(*m, mask));

		TB_SmoothMask brush;
		brush.bAccumulate = accumulate;
		brush.setRadius(0.25f);
		brush.setStrength(0.5f);

		const int row = 3 * 7;
		BrushStrokeController controller(f.project, f.editor);
		controller.Begin({m}, &brush, BrushStrokeController::PickAtVertex(m, row + 2));
		for (int p = 0; p < 20; p++) {
			controller.Update(BrushStrokeController::PickAtVertex(m, row + 3));
			controller.Update(BrushStrokeController::PickAtVertex(m, row + 2));
		}
		f.ApplyRefresh(controller.End());
		return std::vector<float>(m->mask.get(), m->mask.get() + m->nVerts);
	};

	ProjectFixture onceFixture;
	std::vector<float> once = smoothBorder(onceFixture, false);
	ProjectFixture accumulatedFixture;
	std::vector<float> accumulated = smoothBorder(accumulatedFixture, true);

	// Without accumulating, the border only gets as smooth as the mask at the start of the stroke allows.
	// Accumulating keeps spreading it into the columns next to it.
	const int row = 3 * 7;
	CHECK(accumulated[row + 4] > once[row + 4] + 0.02f);
	CHECK(accumulated[row + 1] < once[row + 1] - 0.02f);
}

namespace {
// The body grid with a hard edge: BoneLeft has columns 0 to 4, BoneRight columns 5 to 10. BoneFar shares
// the far corner with BoneRight, so it has weights but none near the edge.
struct WeightEdgeFixture : ProjectFixture {
	static constexpr int row = 5 * 11;

	WeightEdgeFixture() {
		project.AddCustomBoneRef("BoneFar", "", nifly::MatTransform());

		std::unordered_map<uint16_t, float> left, right, farWeights;
		for (uint16_t i = 0; i < 121; i++) {
			if (i % 11 <= 4)
				left[i] = 1.0f;
			else
				right[i] = 1.0f;
		}
		right[120] = 0.5f;
		farWeights[120] = 0.5f;

		auto anim = project.GetWorkAnim();
		anim->SetWeights("Body", "BoneLeft", left);
		anim->SetWeights("Body", "BoneRight", right);
		anim->SetWeights("Body", "BoneFar", farWeights);
		editor.activeBone = "BoneLeft";
	}

	// Smooths BoneLeft with dabs going back and forth across the edge in the middle row
	void SmoothEdge(int passes, bool normalize, bool accumulate) {
		Mesh* m = host.GetShapeMesh("Body");
		REQUIRE(m);

		TB_SmoothWeight brush;
		ops.GetWeightBrushBones("").ApplyTo(brush, project.GetWorkAnim());
		brush.bNormalizeWeights = normalize;
		brush.bAccumulate = accumulate;
		brush.setRadius(0.25f);
		brush.setStrength(0.225f);

		BrushStrokeController controller(project, editor);
		controller.PrepareWeightStroke({body});
		controller.Begin({m}, &brush, BrushStrokeController::PickAtVertex(m, row + 4));
		for (int p = 0; p < passes; p++) {
			controller.Update(BrushStrokeController::PickAtVertex(m, row + 5));
			controller.Update(BrushStrokeController::PickAtVertex(m, row + 4));
		}
		ApplyRefresh(controller.End());
	}

	float Total(uint16_t vertex) { return Weight(body, "BoneLeft", vertex) + Weight(body, "BoneRight", vertex) + Weight(body, "BoneFar", vertex); }
};
} // namespace

TEST_CASE("Smoothing a normalized bone smooths the bones that take its weight", "[OutfitProject]") {
	WeightEdgeFixture f;
	f.SmoothEdge(10, true, false);

	// The edge got softer on both sides
	CHECK(f.Weight(f.body, "BoneLeft", WeightEdgeFixture::row + 4) < 0.95f);
	CHECK(f.Weight(f.body, "BoneLeft", WeightEdgeFixture::row + 5) > 0.05f);

	for (uint16_t i = 0; i < 121; i++) {
		INFO("Vertex " << i);
		// BoneRight takes what BoneLeft gives up, so the weights stay normalized
		CHECK(f.Total(i) == Catch::Approx(1.0f).margin(1e-3));
		// BoneFar has no weight near the edge, so it doesn't get any
		if (i != 120)
			CHECK(f.Weight(f.body, "BoneFar", i) == 0.0f);
	}
	CHECK(f.Weight(f.body, "BoneFar", 120) == Catch::Approx(0.5f));
}

TEST_CASE("Accumulated weight smoothing goes further than one stroke's target", "[OutfitProject]") {
	WeightEdgeFixture once;
	once.SmoothEdge(20, true, false);

	WeightEdgeFixture accumulated;
	accumulated.SmoothEdge(20, true, true);

	// Without accumulating, the edge only gets as smooth as the weights at the start of the stroke allow.
	// Accumulating keeps spreading it into the columns next to it.
	const uint16_t nextColumn = WeightEdgeFixture::row + 3;
	CHECK(accumulated.Weight(accumulated.body, "BoneLeft", nextColumn) < once.Weight(once.body, "BoneLeft", nextColumn) - 0.02f);
	CHECK(accumulated.Total(nextColumn) == Catch::Approx(1.0f).margin(1e-3));
}

TEST_CASE("Painting a normalized bone on vertices without weights gives them all of it", "[OutfitProject]") {
	ProjectFixture f;
	Mesh* m = f.host.GetShapeMesh("Skirt");
	REQUIRE(m);
	f.editor.activeBone = "BoneLeft";

	const bool normalize = GENERATE(false, true);
	TB_Weight brush;
	f.ops.GetWeightBrushBones("").ApplyTo(brush, f.project.GetWorkAnim());
	brush.bNormalizeWeights = normalize;
	brush.setRadius(0.3f);

	// One dab in the middle of the skirt, which has no weights yet
	const int center = 24;
	BrushStrokeController controller(f.project, f.editor);
	controller.PrepareWeightStroke({f.skirt});
	controller.Begin({m}, &brush, BrushStrokeController::PickAtVertex(m, center));
	f.ApplyRefresh(controller.End());

	float painted = f.Weight(f.skirt, "BoneLeft", center);
	if (normalize) {
		// The bone is the only one with weight there, so it has all of it
		CHECK(painted == Catch::Approx(1.0f));
		CHECK(f.Weight(f.skirt, "BoneLeft", center + 1) == Catch::Approx(1.0f));
	}
	else {
		CHECK(painted > 0.0f);
		CHECK(painted < 0.1f);
	}
	CHECK(f.Weight(f.skirt, "BoneLeft", 0) == 0.0f);
	CHECK(f.Weight(f.skirt, "BoneRight", center) == 0.0f);
}

TEST_CASE("Erasing weight only normalizes when the stroke ends", "[OutfitProject]") {
	ProjectFixture f;
	Mesh* m = f.host.GetShapeMesh("Body");
	REQUIRE(m);
	f.editor.activeBone = "BoneLeft";

	const bool normalize = GENERATE(false, true);
	TB_Unweight brush;
	f.ops.GetWeightBrushBones("").ApplyTo(brush, f.project.GetWorkAnim());
	brush.bNormalizeWeights = normalize;
	brush.setRadius(0.25f);
	brush.setStrength(-0.1f);

	// The middle of the body grid has half of each bone
	const uint16_t center = 5 * 11 + 5;
	BrushStrokeController controller(f.project, f.editor);
	controller.PrepareWeightStroke({f.body});
	controller.Begin({m}, &brush, BrushStrokeController::PickAtVertex(m, center));
	controller.Update(BrushStrokeController::PickAtVertex(m, center + 1));
	controller.Update(BrushStrokeController::PickAtVertex(m, center));

	// While erasing, the other bone doesn't take up the weight
	const float erased = f.Weight(f.body, "BoneLeft", center);
	CHECK(erased < 0.45f);
	CHECK(f.Weight(f.body, "BoneRight", center) == Catch::Approx(0.5f));

	f.ApplyRefresh(controller.End());

	CHECK(f.Weight(f.body, "BoneLeft", center) == Catch::Approx(erased));
	if (normalize)
		CHECK(f.Weight(f.body, "BoneRight", center) == Catch::Approx(1.0f - erased));
	else
		CHECK(f.Weight(f.body, "BoneRight", center) == Catch::Approx(0.5f));
}

TEST_CASE("Normalizing weights keeps the largest ones up to the bones per vertex and makes them add up to 1", "[OutfitProject]") {
	ProjectFixture f;
	Mesh* m = f.host.GetShapeMesh("Skirt");
	REQUIRE(m);

	// Vertex 0 has five bones adding up to 1.1, vertex 1 one bone at 0.5, vertex 2 the same but masked
	const std::vector<std::string> bones = {"Bone1", "Bone2", "Bone3", "Bone4", "Bone5"};
	const std::vector<float> weights = {0.4f, 0.3f, 0.2f, 0.12f, 0.08f};
	auto anim = f.project.GetWorkAnim();
	for (size_t b = 0; b < bones.size(); b++) {
		f.project.AddCustomBoneRef(bones[b], "", nifly::MatTransform());
		std::unordered_map<uint16_t, float> w{{0, weights[b]}};
		if (b == 0) {
			w[1] = 0.5f;
			w[2] = 0.5f;
		}
		anim->SetWeights("Skirt", bones[b], w);
	}

	std::vector<float> mask(m->nVerts, 0.0f);
	mask[2] = 1.0f;
	REQUIRE(MaskOps::SetMask(*m, mask));

	UndoStateProject usp;
	size_t changed = 0;
	REQUIRE(f.ops.NormalizeWeights({f.skirt}, usp, &changed).ok);
	CHECK(changed == 2);

	// Skyrim keeps 4 bones per vertex: the smallest weight goes, the rest are scaled from 1.02 to 1
	CHECK(f.Weight(f.skirt, "Bone5", 0) == 0.0f);
	float total = 0.0f;
	for (size_t b = 0; b < 4; b++) {
		CHECK(f.Weight(f.skirt, bones[b], 0) == Catch::Approx(weights[b] / 1.02f));
		total += f.Weight(f.skirt, bones[b], 0);
	}
	CHECK(total == Catch::Approx(1.0f));
	CHECK(f.Weight(f.skirt, "Bone1", 1) == Catch::Approx(1.0f));
	CHECK(f.Weight(f.skirt, "Bone1", 2) == Catch::Approx(0.5f));

	// It's one undo step
	f.ops.ApplyShapeEdits(usp, true);
	CHECK(f.Weight(f.skirt, "Bone5", 0) == Catch::Approx(0.08f));
	CHECK(f.Weight(f.skirt, "Bone1", 0) == Catch::Approx(0.4f));
	CHECK(f.Weight(f.skirt, "Bone1", 1) == Catch::Approx(0.5f));
}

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

TEST_CASE("Fixing clipping leaves masked vertices alone", "[OutfitProject]") {
	// The skirt lies below the body grid, so it clips everywhere
	ProjectFixture f(-0.3f);
	Mesh* m = f.host.GetShapeMesh("Skirt");
	REQUIRE(m);

	std::vector<Vector3> before;
	f.project.GetWorkNif()->GetVertsForShape(f.skirt, before);

	// Columns 0 to 2 masked, column 3 half masked
	std::vector<float> mask(m->nVerts, 0.0f);
	for (int y = 0; y <= 6; y++) {
		for (int x = 0; x <= 2; x++)
			mask[y * 7 + x] = 1.0f;
		mask[y * 7 + 3] = 0.5f;
	}
	REQUIRE(MaskOps::SetMask(*m, mask));

	REQUIRE(f.ops.FixClipping({f.skirt}, ClippingFixMode::Shapes, 1.0f).ok);

	std::vector<Vector3> after;
	f.project.GetWorkNif()->GetVertsForShape(f.skirt, after);

	// Out of the body is along its normal, whichever way the grid faces
	const int row = 3 * 7;
	const float fullMove = std::abs(after[row + 5].z - before[row + 5].z);
	REQUIRE(fullMove > 0.01f);
	CHECK(after[row + 1].z == Catch::Approx(before[row + 1].z));
	CHECK(std::abs(after[row + 3].z - before[row + 3].z) == Catch::Approx(fullMove * 0.5f).margin(fullMove * 0.25f));
}

TEST_CASE("Rigidifying a slider keeps the unmasked part from bending, and can be undone", "[OutfitProject]") {
	ProjectFixture f;
	REQUIRE(f.ops.ConformSliders({f.skirt}, ConformOptions()).ok);

	// A bump in the middle of the skirt's morph
	REQUIRE(f.ops.SetSliderDeltas(f.skirt, "Grow", {{24, Vector3(0.0f, 0.0f, 2.0f)}}, false).ok);

	std::vector<Vector3> before;
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", before).ok);

	// The first row is masked and keeps its deltas
	Mesh* m = f.host.GetShapeMesh("Skirt");
	REQUIRE(m);
	std::vector<float> mask(m->nVerts, 0.0f);
	for (int i = 0; i <= 6; i++)
		mask[i] = 1.0f;
	REQUIRE(MaskOps::SetMask(*m, mask));

	UndoStateProject usp;
	size_t parts = 0;
	OpResult result = f.ops.RigidifySlider({f.skirt}, "Grow", RigidifyOptions(), usp, &parts);
	REQUIRE(result.ok);
	CHECK(parts == 1);
	CHECK(usp.sliderName == "Grow");
	REQUIRE(usp.usss.size() == 1);

	std::vector<Vector3> after;
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", after).ok);
	for (int i = 0; i <= 6; i++)
		CHECK(after[i].z == Catch::Approx(before[i].z));

	// The rest moves as a whole: the bump is gone, the plate tilts at most a little
	CHECK(after[24].z < 1.5f);
	for (size_t i = 7; i < after.size(); i++)
		CHECK(after[i].z == Catch::Approx(after[24].z).margin(0.1));

	// Undo puts the bump back
	f.ApplyRefresh(f.ops.ApplyShapeEdits(usp, true));
	std::vector<Vector3> undone;
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", undone).ok);
	for (size_t i = 0; i < undone.size(); i++)
		CHECK(undone[i].z == Catch::Approx(before[i].z).margin(1e-4));
}

TEST_CASE("Adaptive refining splits only the chosen edges and keeps the mesh closed", "[OutfitProject]") {
	ProjectFixture f;
	REQUIRE(f.ops.ConformSliders({f.skirt}, ConformOptions()).ok);

	// The skirt's edges are 1.67 long, its diagonals 2.36
	AdaptiveRefineOptions options;
	options.select.maxEdgeLength = 2.0f;

	// With columns 0 to 2 masked, only the diagonals of the last three columns of cells have both ends free
	const bool masked = GENERATE(false, true);
	if (masked) {
		Mesh* m = f.host.GetShapeMesh("Skirt");
		REQUIRE(m);
		std::vector<float> mask(m->nVerts, 0.0f);
		for (int y = 0; y <= 6; y++)
			for (int x = 0; x <= 2; x++)
				mask[y * 7 + x] = 1.0f;
		REQUIRE(MaskOps::SetMask(*m, mask));
	}
	const size_t expected = masked ? 18 : 36;

	UndoStateProject usp;
	std::vector<AdaptiveRefineShape> found;
	OpResult result = f.ops.PrepareAdaptiveRefine({f.skirt}, options, usp, &found);
	REQUIRE(result.ok);
	REQUIRE(found.size() == 1);
	CHECK(found[0].selection.edges.size() == expected);
	CHECK(found[0].edges.size() == expected);
	CHECK(found[0].newVertices == expected);
	CHECK(found[0].newTriangles == expected * 2);
	CHECK(usp.undoType == UndoType::Mesh);
	REQUIRE(usp.usss.size() == 1);

	// Nothing changes until the state is applied
	CHECK(f.skirt->GetNumVertices() == 49);

	std::vector<float> noMask;
	f.project.ApplyShapeMeshUndo(f.skirt, noMask, usp.usss[0], false);
	f.ApplyRefresh(result.refresh);
	CHECK(f.skirt->GetNumVertices() == 49 + expected);
	CHECK(f.skirt->GetNumTriangles() == 72 + expected * 2);

	// Every inner edge still has a triangle on each side: no cracks where an edge was split on one side only
	std::vector<Triangle> tris;
	f.skirt->GetTriangles(tris);
	std::map<std::pair<uint16_t, uint16_t>, int> uses;
	for (auto& t : tris)
		for (int i = 0; i < 3; i++) {
			auto e = t.GetEdge(i);
			uses[{std::min(e.p1, e.p2), std::max(e.p1, e.p2)}]++;
		}
	size_t boundary = 0;
	for (auto& u : uses) {
		CHECK(u.second <= 2);
		boundary += u.second == 1 ? 1 : 0;
	}
	CHECK(boundary == 24);

	// The new vertices are on the flat skirt and follow its morph
	std::vector<Vector3> verts, deltas;
	f.project.GetWorkNif()->GetVertsForShape(f.skirt, verts);
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", deltas).ok);
	REQUIRE(deltas.size() == verts.size());
	for (size_t v = 49; v < verts.size(); v++) {
		CHECK(verts[v].z == Catch::Approx(0.5f).margin(1e-4));
		CHECK(deltas[v].z == Catch::Approx(1.0f).margin(1e-3));
	}

	// Undoing takes them out again
	f.project.ApplyShapeMeshUndo(f.skirt, noMask, usp.usss[0], true);
	CHECK(f.skirt->GetNumVertices() == 49);
	CHECK(f.skirt->GetNumTriangles() == 72);
}

namespace {
// A project with one shape. Its two sliders and the weights of its two mirrored bones are different for each vertex.
struct WeldFixture {
	TargetGameScope targetGame{SKYRIMSE};
	TempFolder folder;
	AnimSkeleton skeleton;
	MeshHost host;
	OutfitProject project{skeleton, &host, false};
	NiShape* shape = nullptr;
	Mesh* mesh = nullptr;
	std::vector<Vector3> verts;
	std::vector<TargetDataDiffs> diffs;
	std::vector<std::unordered_map<uint16_t, float>> weights;

	WeldFixture(std::vector<Vector3> shapeVerts, std::vector<Triangle> tris) {
		host.project = &project;

		std::vector<Vector2> uvs(shapeVerts.size());
		NifFile nif;
		nif.Create(nifly::NiVersion::getSSE());
		nif.CreateShapeFromData("Welds", &shapeVerts, &tris, &uvs);
		const auto path = folder.path / "Welds.nif";
		REQUIRE(nif.Save(path) == 0);
		REQUIRE(project.ImportNIF(path.string(), false) == 0);
		shape = project.GetWorkNif()->FindBlockByName<NiShape>("Welds");
		REQUIRE(shape);
		project.GetWorkNif()->GetVertsForShape(shape, verts);
		REQUIRE(verts.size() == shapeVerts.size());

		std::mt19937 random(7);
		auto value = [&] { return static_cast<float>(random() % 1000) / 1000.0f; };
		for (const char* name : {"SliderA", "SliderB"}) {
			diffs.emplace_back();
			for (size_t i = 0; i < verts.size(); i++) {
				const float x = value(), y = value(), z = value();
				diffs.back()[static_cast<uint16_t>(i)] = Vector3(x, y, z);
			}
			project.AddEmptySlider(name);
			project.SetSliderFromDiff(name, shape, diffs.back());
		}

		project.CreateSkinning(shape);
		for (const char* name : {"Arm L", "Arm R"}) {
			weights.emplace_back();
			for (size_t i = 0; i < verts.size(); i++)
				weights.back()[static_cast<uint16_t>(i)] = value() * 0.5f;
			project.AddCustomBoneRef(name, "", nifly::MatTransform());
			project.GetWorkAnim()->SetWeights("Welds", name, weights.back());
		}

		host.BuildMeshes();
		mesh = host.GetShapeMesh("Welds");
		REQUIRE(mesh);
		mesh->CalcWeldVerts();
	}
};

// Strips of quads next to each other, the same on both sides of X = 0. The vertices along their borders are
// split, like UV seams. The first rows of every second strip are collapsed to one point.
void MakeMirroredStrips(int stripsPerSide, int rows, int collapsedRows, std::vector<Vector3>& verts, std::vector<Triangle>& tris) {
	for (int s = -stripsPerSide; s < stripsPerSide; s++) {
		const size_t first = verts.size();
		const bool collapsed = (s < 0 ? -1 - s : s) % 2 == 0;
		for (int r = 0; r < rows; r++) {
			for (int side = 0; side < 2; side++) {
				const float x = static_cast<float>(s + side);
				if (collapsed && r < collapsedRows)
					verts.emplace_back(0.0f, 3.5f, 50.0f);
				else
					verts.emplace_back(x, static_cast<float>(r), std::sin(std::fabs(x) * 1.7f + r * 0.9f));
			}
		}

		for (int r = 0; r + 1 < rows; r++) {
			const uint16_t v = static_cast<uint16_t>(first + r * 2);
			tris.emplace_back(v, static_cast<uint16_t>(v + 1), static_cast<uint16_t>(v + 2));
			tris.emplace_back(static_cast<uint16_t>(v + 1), static_cast<uint16_t>(v + 3), static_cast<uint16_t>(v + 2));
		}
	}
}

// Average distance of all pairs of different values, compared one by one
template<typename T, typename Distance>
float AverageMismatch(const std::vector<T>& a, const std::vector<T>& b, const Distance& distance) {
	double sum = 0.0;
	size_t count = 0;
	for (auto& x : a) {
		for (auto& y : b) {
			if (x != y) {
				sum += distance(x, y);
				count++;
			}
		}
	}
	return count ? static_cast<float>(sum / count) : 0.0f;
}

// The averages of one match in the results of FindVertexAsymmetries, compared with all pairs of its weld sets
void CheckMatchAverages(WeldFixture& f, const SymmetricVertices& symverts, const VertexAsymmetries& asyms, size_t match, double epsilon) {
	INFO("match " << match);
	std::vector<int> p1s, p2s;
	f.mesh->GetWeldSet(symverts.matches[match].first, p1s);
	f.mesh->GetWeldSet(symverts.matches[match].second, p2s);

	REQUIRE(asyms.sliders.size() == 2);
	for (size_t s = 0; s < 2; s++) {
		std::vector<Vector3> a, b;
		for (int p : p1s) {
			a.push_back(f.diffs[s][static_cast<uint16_t>(p)]);
			a.back().x = -a.back().x;
		}
		for (int p : p2s)
			b.push_back(f.diffs[s][static_cast<uint16_t>(p)]);
		const float expected = AverageMismatch(a, b, [](const Vector3& x, const Vector3& y) { return x.DistanceTo(y); });
		CHECK(asyms.sliders[s].aflags[match] == (expected > 0.0f));
		CHECK(asyms.sliders[s].differr[match] == Catch::Approx(expected).epsilon(epsilon));
	}

	REQUIRE(asyms.bones.size() == 2);
	for (size_t bone = 0; bone < 2; bone++) {
		const size_t own = asyms.bones[bone].boneName == "Arm L" ? 0 : 1;
		std::vector<float> a, b;
		for (int p : p1s)
			a.push_back(f.weights[own][static_cast<uint16_t>(p)]);
		for (int p : p2s)
			b.push_back(f.weights[1 - own][static_cast<uint16_t>(p)]);
		const float expected = AverageMismatch(a, b, [](float x, float y) { return std::fabs(x - y); });
		CHECK(asyms.bones[bone].aflags[match] == (expected > 0.0f));
		CHECK(asyms.bones[bone].weighterr[match] == Catch::Approx(expected).epsilon(epsilon));
	}
}
} // namespace

TEST_CASE("Refining splits the edges of thousands of triangles that meet at one point", "[OutfitProject][welds]") {
	// Separate triangles around one point, so each edge to it has a welded copy on the next triangle
	static constexpr int count = 6000;
	std::vector<Vector3> verts;
	std::vector<Triangle> tris;
	auto ring = [](int i) { return Vector3(static_cast<float>(i % count % 80), static_cast<float>(i % count / 80), 0.0f); };
	for (int i = 0; i < count; i++) {
		verts.push_back(ring(i));
		verts.push_back(ring(i + 1));
		verts.emplace_back(20.0f, 20.0f, 30.0f);
		const uint16_t v = static_cast<uint16_t>(i * 3);
		tris.emplace_back(v, static_cast<uint16_t>(v + 1), static_cast<uint16_t>(v + 2));
	}
	WeldFixture f(verts, tris);

	UndoStateShape uss;
	std::vector<bool> pincs(verts.size(), true);
	std::vector<nifly::Edge> badEdges;
	REQUIRE(f.project.PrepareRefineMesh(f.shape, uss, pincs, f.mesh->weldVerts, true, &badEdges));
	CHECK(badEdges.empty());

	// One vertex on each outer edge, and one on both copies of each edge to the point
	CHECK(uss.addVerts.size() == count * 3);
	CHECK(uss.delTris.size() == count);
	CHECK(uss.addTris.size() == count * 4);

	std::map<std::tuple<float, float, float>, int> positions;
	for (auto& v : uss.addVerts)
		positions[{v.pos.x, v.pos.y, v.pos.z}]++;
	bool allPaired = true;
	for (int i = 0; i < count; i++) {
		const Vector3 middle = (ring(i) + Vector3(20.0f, 20.0f, 30.0f)) * 0.5f;
		allPaired = allPaired && positions[{middle.x, middle.y, middle.z}] == 2;
	}
	CHECK(allPaired);
}

TEST_CASE("Refining reports the bad edges of collapsed triangles without comparing all welded vertices", "[OutfitProject][welds]") {
	std::vector<Vector3> verts;
	std::vector<Triangle> tris;
	MakeMirroredStrips(170, 25, 18, verts, tris);
	WeldFixture f(verts, tris);
	const auto* group = f.mesh->weldVerts.FindGroup(169 * 50);
	REQUIRE(group);
	REQUIRE(group->size() == 6120);

	// This never ended when each edge combined all vertices of the group
	UndoStateShape uss;
	std::vector<bool> pincs(verts.size(), true);
	std::vector<nifly::Edge> badEdges;
	CHECK_FALSE(f.project.PrepareRefineMesh(f.shape, uss, pincs, f.mesh->weldVerts, false, &badEdges));

	// Every edge inside of the group is bad, and listed once
	std::map<std::pair<int, int>, int> reported;
	for (auto& e : badEdges)
		reported[{e.p1, e.p2}]++;
	size_t inside = 0, missing = 0, repeated = 0;
	for (auto& t : tris) {
		for (int i = 0; i < 3; i++) {
			const nifly::Edge e = t.GetEdge(i);
			if (!(f.verts[e.p1] == f.verts[e.p2]))
				continue;
			inside++;
			auto it = reported.find({e.p1, e.p2});
			missing += it == reported.end() ? 1 : 0;
			repeated += it != reported.end() && it->second > 1 ? 1 : 0;
		}
	}
	CHECK(inside > 17000);
	CHECK(missing == 0);
	CHECK(repeated == 0);

	// Without a list it only fails
	UndoStateShape failed;
	CHECK_FALSE(f.project.PrepareRefineMesh(f.shape, failed, pincs, f.mesh->weldVerts, false));
}

TEST_CASE("Refining reports the welded edges with triangles of the same orientation", "[OutfitProject][welds]") {
	// Three separate triangles on the edge from (0, 0, 0) to (1, 0, 0), and one that isn't connected to them
	const Vector3 a(0.0f, 0.0f, 0.0f), b(1.0f, 0.0f, 0.0f);
	const std::vector<Vector3> verts = {a, b, Vector3(0.0f, 1.0f, 0.0f), a, b, Vector3(0.0f, 0.0f, 1.0f), b, a, Vector3(0.0f, -1.0f, 0.0f),
										Vector3(5.0f, 0.0f, 0.0f), Vector3(6.0f, 0.0f, 0.0f), Vector3(5.0f, 1.0f, 0.0f)};
	const bool sameOrientation = GENERATE(true, false);
	std::vector<Triangle> tris = {Triangle(0, 1, 2), Triangle(6, 7, 8), Triangle(9, 10, 11)};
	if (sameOrientation)
		tris.emplace_back(3, 4, 5);
	WeldFixture f(verts, tris);

	UndoStateShape uss;
	std::vector<bool> pincs(verts.size(), true);
	std::vector<nifly::Edge> badEdges;
	CHECK(f.project.PrepareRefineMesh(f.shape, uss, pincs, f.mesh->weldVerts, true, &badEdges) == !sameOrientation);
	if (sameOrientation) {
		// Only edges between the two points, and at least one of the two in the same direction
		CHECK_FALSE(badEdges.empty());
		for (auto& e : badEdges)
			CHECK(((e.p1 == 0 && e.p2 == 1) || (e.p1 == 3 && e.p2 == 4) || (e.p1 == 6 && e.p2 == 7)));
	}
	else {
		CHECK(badEdges.empty());
		CHECK(uss.addVerts.size() == 9);
	}
}

TEST_CASE("Asymmetries of welded vertices match comparing every pair", "[OutfitProject][welds]") {
	std::vector<Vector3> verts;
	std::vector<Triangle> tris;
	MakeMirroredStrips(4, 6, 2, verts, tris);
	WeldFixture f(verts, tris);

	SymmetricVertices symverts;
	VertexAsymmetries asyms;
	f.project.MatchSymmetricVertices(f.shape, f.mesh->weldVerts, symverts);
	f.project.FindVertexAsymmetries(f.shape, symverts, f.mesh->weldVerts, asyms);
	CHECK(symverts.unmatched.empty());
	REQUIRE_FALSE(symverts.matches.empty());
	for (size_t i = 0; i < symverts.matches.size(); i++) {
		CHECK_FALSE(asyms.positions[i]);
		CheckMatchAverages(f, symverts, asyms, i, 1e-4);
	}
}

TEST_CASE("Thousands of vertices at one point are checked for asymmetries and symmetrized", "[OutfitProject][welds]") {
	std::vector<Vector3> verts;
	std::vector<Triangle> tris;
	MakeMirroredStrips(170, 25, 18, verts, tris);
	WeldFixture f(verts, tris);

	SymmetricVertices symverts;
	VertexAsymmetries asyms;
	f.project.MatchSymmetricVertices(f.shape, f.mesh->weldVerts, symverts);
	f.project.FindVertexAsymmetries(f.shape, symverts, f.mesh->weldVerts, asyms);

	// The averages of the big group are estimated
	size_t big = symverts.matches.size();
	std::vector<int> group;
	for (size_t i = 0; i < symverts.matches.size() && big == symverts.matches.size(); i++) {
		f.mesh->GetWeldSet(symverts.matches[i].first, group);
		if (group.size() > 1000)
			big = i;
	}
	REQUIRE(big < symverts.matches.size());
	CHECK(group.size() == 6120);
	CHECK(symverts.matches[big].first == symverts.matches[big].second);
	CHECK_FALSE(asyms.positions[big]);
	CheckMatchAverages(f, symverts, asyms, big, 0.05);

	VertexAsymmetryTasks tasks;
	tasks.doPos = true;
	tasks.doSliders.assign(asyms.sliders.size(), true);
	tasks.doBones.assign(asyms.bones.size(), true);
	UndoStateShape uss;
	f.project.PrepareSymmetrizeVertices(f.shape, uss, symverts, asyms, tasks, f.mesh->weldVerts, std::vector<bool>(verts.size(), true), {}, {});

	// All vertices of the group get the same slider data, without X as they are in the middle
	const std::set<int> inGroup(group.begin(), group.end());
	size_t changed = 0, different = 0;
	const UndoStateVertex* first = nullptr;
	for (auto& v : uss.addVerts) {
		if (!inGroup.count(v.index))
			continue;
		changed++;
		if (!first)
			first = &v;
		REQUIRE(v.diffs.size() == 2);
		for (size_t d = 0; d < 2; d++)
			if (v.diffs[d].diff.x != 0.0f || !(v.diffs[d].diff == first->diffs[d].diff))
				different++;
	}
	CHECK(changed == group.size());
	CHECK(different == 0);
}

TEST_CASE("The average asymmetry of a huge weld group counts the value most vertices share", "[OutfitProject][welds]") {
	std::vector<Vector3> verts;
	std::vector<Triangle> tris;
	MakeMirroredStrips(40, 25, 18, verts, tris);
	WeldFixture f(verts, tris);

	// Most vertices of the group have the same diff, and hundreds of others have one of their own
	const auto* group = f.mesh->weldVerts.FindGroup(39 * 50);
	REQUIRE(group);
	REQUIRE(group->size() == 1440);
	const size_t firstShared = GENERATE(0, 1, 2, 3);
	for (size_t i = 0; i < group->size(); i++) {
		const bool shared = i >= firstShared && (i < 10 || i % 4 != 0);
		const uint16_t p = static_cast<uint16_t>((*group)[i]);
		for (auto& diffs : f.diffs)
			diffs[p] = shared ? Vector3(0.0f, 50.0f, 0.0f) : Vector3(0.0f, 0.0f, static_cast<float>(i) * 0.001f);
	}
	f.project.SetSliderFromDiff("SliderA", f.shape, f.diffs[0]);
	f.project.SetSliderFromDiff("SliderB", f.shape, f.diffs[1]);

	SymmetricVertices symverts;
	VertexAsymmetries asyms;
	f.project.MatchSymmetricVertices(f.shape, f.mesh->weldVerts, symverts);
	f.project.FindVertexAsymmetries(f.shape, symverts, f.mesh->weldVerts, asyms);

	const int least = f.mesh->LeastWeldedVertexIndex(39 * 50);
	size_t checked = 0;
	for (size_t i = 0; i < symverts.matches.size(); i++) {
		if (symverts.matches[i].first != least)
			continue;
		CheckMatchAverages(f, symverts, asyms, i, 0.05);
		checked++;
	}
	CHECK(checked == 1);
}

namespace {
// The definition of CalculateAsymmetricTriangleVertexMask: looks for a mirrored triangle with all combinations
// of the vertices welded to the three mirrored corners
std::vector<bool> AsymmetricTrianglesByCombinations(WeldFixture& f) {
	SymmetricVertices symverts;
	f.project.MatchSymmetricVertices(f.shape, f.mesh->weldVerts, symverts);
	std::vector<std::vector<int>> welds(f.verts.size());
	for (size_t i = 0; i < welds.size(); i++)
		f.mesh->GetWeldSet(static_cast<int>(i), welds[i]);
	std::vector<int> mirror(f.verts.size(), -1);
	for (auto& match : symverts.matches) {
		for (int p : welds[match.first])
			mirror[p] = match.second;
		for (int p : welds[match.second])
			mirror[p] = match.first;
	}

	std::vector<Triangle> tris;
	f.shape->GetTriangles(tris);
	std::set<std::tuple<int, int, int>> existing;
	for (Triangle t : tris) {
		t.rot();
		existing.insert({t.p1, t.p2, t.p3});
	}

	std::vector<bool> mask(f.verts.size(), false);
	for (auto& t : tris) {
		const int m1 = mirror[t.p1], m2 = mirror[t.p3], m3 = mirror[t.p2];
		bool found = false;
		if (m1 >= 0 && m2 >= 0 && m3 >= 0) {
			for (int w1 : welds[m1]) {
				for (int w2 : welds[m2]) {
					for (int w3 : welds[m3]) {
						Triangle mirrored(static_cast<uint16_t>(w1), static_cast<uint16_t>(w2), static_cast<uint16_t>(w3));
						mirrored.rot();
						found = found || existing.count({mirrored.p1, mirrored.p2, mirrored.p3}) > 0;
					}
				}
			}
		}
		if (!found)
			for (int corner : {t.p1, t.p2, t.p3})
				for (int p : welds[corner])
					mask[p] = true;
	}
	return mask;
}
} // namespace

TEST_CASE("Triangles without a mirrored one match comparing all welded vertices", "[OutfitProject][welds]") {
	std::vector<Vector3> verts;
	std::vector<Triangle> tris;
	const int collapsedRows = GENERATE(0, 1, 3);
	MakeMirroredStrips(4, 6, collapsedRows, verts, tris);

	// The diagonals of the two sides aren't mirrored, so flip the quads of one side to match, except for a few
	const bool mirrored = GENERATE(true, false);
	if (mirrored) {
		for (size_t t = 0; t < tris.size() / 2; t += 2) {
			if (t == 14)
				continue;
			const uint16_t v = tris[t].p1;
			tris[t] = Triangle(v, static_cast<uint16_t>(v + 1), static_cast<uint16_t>(v + 3));
			tris[t + 1] = Triangle(v, static_cast<uint16_t>(v + 3), static_cast<uint16_t>(v + 2));
		}
	}
	// One that uses the same vertex twice
	tris.emplace_back(static_cast<uint16_t>(8), static_cast<uint16_t>(8), static_cast<uint16_t>(9));

	WeldFixture f(verts, tris);
	const std::vector<bool> mask = f.project.CalculateAsymmetricTriangleVertexMask(f.shape, f.mesh->weldVerts);
	CHECK(mask == AsymmetricTrianglesByCombinations(f));
	CHECK(std::count(mask.begin(), mask.end(), true) > 0);
	if (mirrored)
		CHECK(std::count(mask.begin(), mask.end(), false) > 0);
}

TEST_CASE("Triangles with thousands of vertices at one point are checked for mirrored ones", "[OutfitProject][welds]") {
	std::vector<Vector3> verts;
	std::vector<Triangle> tris;
	MakeMirroredStrips(170, 25, 18, verts, tris);
	WeldFixture f(verts, tris);

	// Combining three weld sets of 6120 vertices for each collapsed triangle never ended
	const std::vector<bool> mask = f.project.CalculateAsymmetricTriangleVertexMask(f.shape, f.mesh->weldVerts);
	REQUIRE(mask.size() == verts.size());

	// Welded vertices are all in the mask or none of them
	size_t split = 0;
	for (size_t i = 0; i < mask.size(); i++)
		split += mask[i] != mask[f.mesh->LeastWeldedVertexIndex(static_cast<int>(i))] ? 1 : 0;
	CHECK(split == 0);
}

TEST_CASE("One different vertex in a huge weld group is an asymmetry", "[OutfitProject][welds]") {
	std::vector<Vector3> verts;
	std::vector<Triangle> tris;
	MakeMirroredStrips(40, 25, 18, verts, tris);
	WeldFixture f(verts, tris);

	// All vertices have the same data, except for one of the group
	const auto* group = f.mesh->weldVerts.FindGroup(39 * 50);
	REQUIRE(group);
	REQUIRE(group->size() == 1440);
	TargetDataDiffs same, oneOff;
	for (size_t i = 0; i < verts.size(); i++)
		same[static_cast<uint16_t>(i)] = oneOff[static_cast<uint16_t>(i)] = Vector3(0.0f, 1.0f, 0.0f);
	oneOff[static_cast<uint16_t>((*group)[1000])] = Vector3(0.0f, 1.0f, 3.0f);
	f.project.SetSliderFromDiff("SliderA", f.shape, same);
	f.project.SetSliderFromDiff("SliderB", f.shape, oneOff);

	SymmetricVertices symverts;
	VertexAsymmetries asyms;
	f.project.MatchSymmetricVertices(f.shape, f.mesh->weldVerts, symverts);
	f.project.FindVertexAsymmetries(f.shape, symverts, f.mesh->weldVerts, asyms);

	REQUIRE(asyms.sliders.size() == 1);
	CHECK(asyms.sliders[0].sliderName == "SliderB");
	const int least = f.mesh->LeastWeldedVertexIndex(39 * 50);
	size_t flagged = 0;
	for (size_t i = 0; i < symverts.matches.size(); i++) {
		if (!asyms.sliders[0].aflags[i])
			continue;
		flagged++;
		CHECK(symverts.matches[i].first == least);
		CHECK(asyms.sliders[0].differr[i] == Catch::Approx(3.0f));
	}
	CHECK(flagged == 1);
}

TEST_CASE("Mesh edits keep the LOD triangles of a Starfield shape on its vertices", "[OutfitProject]") {
	TargetGameScope targetGame{SF};
	TempFolder folder;
	AnimSkeleton skeleton;
	MeshHost host;
	OutfitProject project{skeleton, &host, false};
	host.project = &project;

	// 5 x 5 grid, LOD 0 with every other triangle, LOD 1 with the first and last one
	std::vector<Vector3> gridVerts;
	std::vector<Triangle> gridTris;
	std::vector<Vector2> gridUvs;
	MakeGrid(4, 10.0f, 0.0f, gridVerts, gridTris, gridUvs);
	std::vector<std::vector<Triangle>> originalLods(2);
	for (size_t t = 0; t < gridTris.size(); t += 2)
		originalLods[0].push_back(gridTris[t]);
	originalLods[1] = {gridTris.front(), gridTris.back()};
	{
		NifFile nif;
		nif.Create(nifly::NiVersion::getSF());
		auto block = std::make_unique<nifly::BSGeometry>();
		block->name.get() = "Grid";
		block->SetInternalGeomData(true);
		auto meshSlot = block->AddMesh();
		meshSlot->flags = 64;
		auto& mesh = meshSlot->meshData;
		mesh.version = 2;
		mesh.scale = 1.0f;
		mesh.nVertices = static_cast<uint32_t>(gridVerts.size());
		mesh.Create(nif.GetHeader().GetVersion(), &gridVerts, nullptr, &gridUvs, nullptr);
		mesh.tris = gridTris;
		mesh.normals.assign(gridVerts.size(), Vector3(0, 0, 1));
		mesh.lods = originalLods;
		nif.GetRootNode()->childRefs.AddBlockRef(nif.GetHeader().AddBlock(std::move(block)));
		REQUIRE(nif.Save(folder.path / "Grid.nif") == 0);
	}
	REQUIRE(project.ImportNIF((folder.path / "Grid.nif").string(), false) == 0);
	auto shape = project.GetWorkNif()->FindBlockByName<nifly::BSGeometry>("Grid");
	REQUIRE(shape);
	auto meshData = dynamic_cast<nifly::BSGeometryMeshData*>(shape->GetGeomData());
	REQUIRE(meshData);
	REQUIRE(meshData->lods == originalLods);

	std::vector<float> noMask;

	SECTION("Deleting vertices drops their LOD triangles and renumbers the rest, undo brings them back") {
		// Vertex 0 is only in the first triangle, which is in both LODs
		UndoStateShape uss;
		uss.shapeName = "Grid";
		REQUIRE_FALSE(project.PrepareDeleteVerts(shape, {{0, 1.0f}}, uss));
		REQUIRE(uss.delVerts.size() == 1);

		auto shiftedDown = [](std::vector<Triangle> lod) {
			lod.erase(lod.begin());
			for (auto& t : lod) {
				t.p1--;
				t.p2--;
				t.p3--;
			}
			return lod;
		};
		const std::vector<std::vector<Triangle>> expected{shiftedDown(originalLods[0]), shiftedDown(originalLods[1])};

		project.ApplyShapeMeshUndo(shape, noMask, uss, false);
		CHECK(shape->GetNumVertices() == 24);
		CHECK(meshData->lods == expected);

		project.ApplyShapeMeshUndo(shape, noMask, uss, true);
		CHECK(shape->GetNumVertices() == 25);
		CHECK(meshData->lods == originalLods);

		// Redo
		project.ApplyShapeMeshUndo(shape, noMask, uss, false);
		CHECK(meshData->lods == expected);

		// The saved LODs are the edited ones
		std::stringstream stream(std::ios::in | std::ios::out | std::ios::binary);
		REQUIRE(project.GetWorkNif()->Save(stream) == 0);
		NifFile reloaded;
		REQUIRE(reloaded.Load(stream) == 0);
		auto reloadedShape = reloaded.FindBlockByName<nifly::BSGeometry>("Grid");
		REQUIRE(reloadedShape);
		auto reloadedData = dynamic_cast<nifly::BSGeometryMeshData*>(reloadedShape->GetGeomData());
		REQUIRE(reloadedData);
		CHECK(reloadedData->nVertices == 24);
		CHECK(reloadedData->lods == expected);
	}

	SECTION("Inserting vertices renumbers the LOD triangles") {
		UndoStateShape uss;
		uss.shapeName = "Grid";
		UndoStateVertex added;
		added.index = 0;
		added.pos = Vector3(-1.0f, 0.0f, 0.0f);
		uss.addVerts.push_back(added);

		project.ApplyShapeMeshUndo(shape, noMask, uss, false);
		CHECK(shape->GetNumVertices() == 26);
		REQUIRE(meshData->lods.size() == 2);
		REQUIRE(meshData->lods[0].size() == originalLods[0].size());
		for (size_t t = 0; t < originalLods[0].size(); t++) {
			CHECK(meshData->lods[0][t].p1 == originalLods[0][t].p1 + 1);
			CHECK(meshData->lods[0][t].p2 == originalLods[0][t].p2 + 1);
			CHECK(meshData->lods[0][t].p3 == originalLods[0][t].p3 + 1);
		}

		project.ApplyShapeMeshUndo(shape, noMask, uss, true);
		CHECK(shape->GetNumVertices() == 25);
		CHECK(meshData->lods == originalLods);
	}
}

namespace {
// The fixture's project, saved as set "A" into a project folder of its own
struct SavedProjectFixture : ProjectFixture {
	TempFolder projectFolder;
	ProjectPathScope projectPath{projectFolder.path};

	std::string Save(const std::string& setName = "A",
					 const std::string& nifName = "Shared.nif",
					 SharedFilesCheck check = SharedFilesCheck::Now,
					 const SliderSetIndex* index = nullptr) {
		wxFileName setFile(wxString::FromUTF8((projectFolder.path / "SliderSets" / (setName + ".osp")).u8string()));
		return project.Save(setFile, wxString::FromUTF8(setName), "Shared", wxString::FromUTF8(nifName), "meshes", setName, false, true, false, false, "", "", check, index);
	}

	std::filesystem::path DataPath(const std::string& fileName) const { return projectFolder.path / "ShapeData" / "Shared" / fileName; }

	// A second project in its own file that uses the shared NIF, with data of its own in the shared .osd
	void AddOtherProject() {
		SliderSet other;
		other.SetName("B");
		other.SetDataFolder("Shared");
		other.SetInputFile("Shared.nif");
		other.AddShapeTarget("Skirt", "Skirt");
		size_t slider = other.CreateSlider("Flare");
		other[slider].AddDataFile("Skirt", "SkirtFlare", "Shared.osd" + std::string(PathSepStr) + "SkirtFlare");

		SliderSetFile otherFile;
		otherFile.New((projectFolder.path / "SliderSets" / "B.osp").u8string());
		otherFile.UpdateSet(other);
		REQUIRE(otherFile.Save());

		OSDataFile osd;
		REQUIRE(osd.Read(DataPath("Shared.osd").u8string()));
		osd.SetDataDiff("SkirtFlare", TargetDataDiffs{{0, Vector3(1.0f, 0.0f, 0.0f)}});
		REQUIRE(osd.Write(DataPath("Shared.osd").u8string()));
	}

	std::set<std::string> OSDDataNames() const {
		OSDataFile osd;
		REQUIRE(osd.Read(DataPath("Shared.osd").u8string()));
		std::set<std::string> names;
		for (auto& data : osd.GetDataDiffs())
			names.insert(data.first);
		return names;
	}
};
} // namespace

TEST_CASE("Saving keeps the slider data of other projects in the same .osd file", "[OutfitProject]") {
	SavedProjectFixture f;
	REQUIRE(f.Save().empty());
	CHECK(f.OSDDataNames() == std::set<std::string>{"BodyGrow"});

	f.AddOtherProject();
	REQUIRE(f.Save().empty());
	CHECK(f.OSDDataNames() == std::set<std::string>{"BodyGrow", "SkirtFlare"});

	// Without the other project, its data isn't kept
	std::filesystem::remove(f.projectFolder.path / "SliderSets" / "B.osp");
	REQUIRE(f.Save().empty());
	CHECK(f.OSDDataNames() == std::set<std::string>{"BodyGrow"});
}

TEST_CASE("Saving asks before a shared NIF file loses shapes that other projects use", "[OutfitProject]") {
	SavedProjectFixture f;
	REQUIRE(f.Save().empty());
	f.AddOtherProject();

	// The unattended host answers no, so nothing is written
	f.project.DeleteShape(f.skirt);
	CHECK_FALSE(f.Save().empty());

	NifFile nif;
	REQUIRE(nif.Load(f.DataPath("Shared.nif")) == 0);
	CHECK(nif.FindBlockByName<NiShape>("Skirt"));

	// A NIF of its own is fine
	CHECK(f.Save("A", "Own.nif").empty());
}

TEST_CASE("Saving without looking for other projects keeps all other data in the .osd file", "[OutfitProject]") {
	SavedProjectFixture f;
	REQUIRE(f.Save().empty());
	f.AddOtherProject();
	std::filesystem::remove(f.projectFolder.path / "SliderSets" / "B.osp");

	// Nobody uses SkirtFlare any more, but that isn't known without looking
	REQUIRE(f.Save("A", "Shared.nif", SharedFilesCheck::Skip).empty());
	CHECK(f.OSDDataNames() == std::set<std::string>{"BodyGrow", "SkirtFlare"});

	REQUIRE(f.Save().empty());
	CHECK(f.OSDDataNames() == std::set<std::string>{"BodyGrow"});

	// It doesn't ask about shapes of the NIF file either
	f.AddOtherProject();
	f.project.DeleteShape(f.skirt);
	CHECK(f.Save("A", "Shared.nif", SharedFilesCheck::Skip).empty());
}

TEST_CASE("Saving uses the index loaded before for the same files", "[OutfitProject]") {
	SavedProjectFixture f;
	REQUIRE(f.Save().empty());
	f.AddOtherProject();
	const std::string projectPath = f.projectFolder.path.u8string();

	SliderSetIndex index(projectPath, {"Shared.nif", "Shared.osd"});
	REQUIRE(f.Save("A", "Shared.nif", SharedFilesCheck::Index, &index).empty());
	CHECK(f.OSDDataNames() == std::set<std::string>{"BodyGrow", "SkirtFlare"});

	std::filesystem::remove(f.projectFolder.path / "SliderSets" / "B.osp");
	SliderSetIndex withoutOther(projectPath, {"Shared.nif", "Shared.osd"});
	REQUIRE(f.Save("A", "Shared.nif", SharedFilesCheck::Index, &withoutOther).empty());
	CHECK(f.OSDDataNames() == std::set<std::string>{"BodyGrow"});

	// An index for other files says nothing about these, so all data is kept
	f.AddOtherProject();
	std::filesystem::remove(f.projectFolder.path / "SliderSets" / "B.osp");
	SliderSetIndex otherFiles(projectPath, {"Other.nif", "Other.osd"});
	REQUIRE(f.Save("A", "Shared.nif", SharedFilesCheck::Index, &otherFiles).empty());
	CHECK(f.OSDDataNames() == std::set<std::string>{"BodyGrow", "SkirtFlare"});
}

namespace {
// A variant or add-on of the saved fixture project "A", which has "Grow" data for the body and the skirt
struct DerivedProjectFixture : SavedProjectFixture {
	NonInteractiveHost derivedHost;
	OutfitProject derived{skeleton, &derivedHost, false};

	explicit DerivedProjectFixture(bool addOn) {
		TargetDataDiffs grow;
		for (uint16_t i = 0; i < skirt->GetNumVertices(); i++)
			grow[i] = Vector3(0.0f, 0.0f, 0.5f);
		project.SetSliderFromDiff("Grow", skirt, grow);
		REQUIRE(Save().empty());

		REQUIRE(derived.CreateFromBase((projectFolder.path / "SliderSets" / "A.osp").u8string(), "A", addOn, addOn ? "A Extra" : "A Variant") == 0);
	}

	std::string SaveDerived(const std::string& nifName) {
		wxFileName setFile(wxString::FromUTF8((projectFolder.path / "SliderSets" / "Derived.osp").u8string()));
		return derived.Save(setFile, derived.mOutfitName, "Shared", wxString::FromUTF8(nifName), "meshes", "Derived", false, true, false, false, "", "");
	}

	SliderSet LoadSaved(const std::string& setName) {
		SliderSetFile file((projectFolder.path / "SliderSets" / "Derived.osp").u8string());
		SliderSet set;
		REQUIRE(file.GetSet(setName, set, true, "", false) == 0);
		return set;
	}

	std::set<std::string> DataNames(const std::string& osdName) const {
		std::set<std::string> names;
		OSDataFile osd;
		if (osd.Read(DataPath(osdName).u8string()))
			for (auto& data : osd.GetDataDiffs())
				names.insert(data.first);
		return names;
	}

	NiShape* DerivedShape(const std::string& name) { return derived.GetWorkNif()->FindBlockByName<NiShape>(name); }
};

const DiffInfo* FindDataFile(SliderSet& set, const std::string& sliderName, const std::string& target) {
	for (auto& df : set[sliderName].dataFiles)
		if (df.targetName == target)
			return &df;
	return nullptr;
}
} // namespace

TEST_CASE("Variants only save the slider data they change", "[OutfitProject]") {
	DerivedProjectFixture f(false);
	REQUIRE(f.SaveDerived("A Variant.nif").empty());

	SliderSet saved = f.LoadSaved("A Variant");
	CHECK(saved.GetBaseProjectName() == "A");
	CHECK_FALSE(saved.GetBaseProjectID().empty());
	CHECK_FALSE(saved.GetProjectID().empty());
	CHECK(saved.GetProjectID() != saved.GetBaseProjectID());
	CHECK(saved["Grow"].bInherited);
	CHECK(FindDataFile(saved, "Grow", "Skirt")->bInherited);
	CHECK(f.DataNames("A Variant.osd").empty());
	CHECK(f.DataNames("Shared.osd") == std::set<std::string>{"BodyGrow", "SkirtGrow"});

	// Editing inherited data makes it an override of the variant's own
	NiShape* skirt = f.DerivedShape("Skirt");
	REQUIRE(skirt);
	f.derived.EnsureSliderDataLocal("Grow", skirt);
	f.derived.SetSliderFromDiff("Grow", skirt, TargetDataDiffs{{0, Vector3(0.0f, 0.0f, 2.0f)}});
	REQUIRE(f.SaveDerived("A Variant.nif").empty());

	saved = f.LoadSaved("A Variant");
	CHECK_FALSE(FindDataFile(saved, "Grow", "Skirt")->bInherited);
	CHECK(FindDataFile(saved, "Grow", "Body")->bInherited);
	CHECK(f.DataNames("A Variant.osd") == std::set<std::string>{"SkirtGrow"});

	std::vector<SliderDataLocation> locations;
	f.derived.GetSliderDataLocations(locations, "Grow");
	for (auto& location : locations) {
		CHECK(location.inherited == (location.key.targetName == "Body"));
		CHECK(location.overridden == (location.key.targetName == "Skirt"));
	}

	// Reverting brings back the base project's data
	EditorState editor;
	ProjectOperations ops{f.derived, editor};
	std::vector<Vector3> deltas;
	REQUIRE(ops.GetSliderDeltas(skirt, "Grow", deltas).ok);
	CHECK(deltas[0].z == Catch::Approx(2.0f));

	SliderDataKey skirtKey{"Grow", "Skirt", "SkirtGrow"};
	REQUIRE(f.derived.RevertSliderDataToBase(skirtKey));
	REQUIRE(ops.GetSliderDeltas(skirt, "Grow", deltas).ok);
	CHECK(deltas[0].z == Catch::Approx(0.5f));
	CHECK(deltas[5].z == Catch::Approx(0.5f));

	REQUIRE(f.SaveDerived("A Variant.nif").empty());
	saved = f.LoadSaved("A Variant");
	CHECK(FindDataFile(saved, "Grow", "Skirt")->bInherited);
}

TEST_CASE("A variant can't save over the NIF file of its base project", "[OutfitProject]") {
	DerivedProjectFixture f(false);
	CHECK_FALSE(f.SaveDerived("Shared.nif").empty());
	CHECK(f.SaveDerived("A Variant.nif").empty());
}

TEST_CASE("Variants hide the base sliders they delete or rename", "[OutfitProject]") {
	DerivedProjectFixture f(false);
	f.derived.AddEmptySlider("Own");
	CHECK_FALSE(f.derived.SliderFromBase("Own"));
	CHECK(f.derived.SliderFromBase("Grow"));

	// Renaming takes the slider's data from the base project
	CHECK(f.derived.RenameDisconnectsFromBase("Grow", "").size() == 2);
	CHECK(f.derived.RenameDisconnectsFromBase("", "Skirt").size() == 1);
	CHECK(f.derived.RenameDisconnectsFromBase("Own", "").empty());

	size_t growIndex = 0;
	REQUIRE(f.derived.SliderIndexFromName("Grow", growIndex));
	f.derived.SetSliderName(growIndex, "Lift");
	CHECK(f.derived.RenameDisconnectsFromBase("Lift", "").empty());
	REQUIRE(f.SaveDerived("A Variant.nif").empty());

	SliderSet saved = f.LoadSaved("A Variant");
	CHECK(saved.GetRemovedSliders() == std::vector<std::string>{"Grow"});
	CHECK_FALSE(saved["Lift"].bInherited);
	CHECK(f.DataNames("A Variant.osd") == std::set<std::string>{"BodyLift", "SkirtLift"});

	// With the base project merged in, Grow stays left out
	SliderSetFile file((f.projectFolder.path / "SliderSets" / "Derived.osp").u8string());
	SliderSet resolved;
	REQUIRE(file.GetSet("A Variant", resolved) == 0);
	CHECK_FALSE(resolved.SliderExists("Grow"));
	CHECK(resolved.SliderExists("Lift"));
}

TEST_CASE("Add-ons save their own slider data without a NIF file", "[OutfitProject]") {
	DerivedProjectFixture f(true);
	auto nifTime = std::filesystem::last_write_time(f.DataPath("Shared.nif"));

	f.derived.AddEmptySlider("Extra");
	NiShape* skirt = f.DerivedShape("Skirt");
	REQUIRE(skirt);
	f.derived.SetSliderFromDiff("Extra", skirt, TargetDataDiffs{{0, Vector3(1.0f, 0.0f, 0.0f)}});

	// The NIF name passed in doesn't matter, an add-on uses the base project's
	REQUIRE(f.SaveDerived("Ignored.nif").empty());
	CHECK_FALSE(std::filesystem::exists(f.DataPath("Ignored.nif")));
	CHECK(std::filesystem::last_write_time(f.DataPath("Shared.nif")) == nifTime);
	CHECK(f.DataNames("A Extra.osd") == std::set<std::string>{"SkirtExtra"});
	CHECK(f.DataNames("Shared.osd") == std::set<std::string>{"BodyGrow", "SkirtGrow"});

	SliderSetFile file((f.projectFolder.path / "SliderSets" / "Derived.osp").u8string());
	CHECK(file.IsAddOn("A Extra"));
	SliderSet saved = f.LoadSaved("A Extra");
	CHECK(saved.GetSliderDataFile() == "A Extra.osd");
	CHECK(saved.GetInputFile() == "Shared.nif");
	CHECK(saved.GetShapeVertexCount("Skirt") == skirt->GetNumVertices());

	// Changed shapes can't be saved with an add-on, the unattended host doesn't make it a variant
	f.derived.DeleteShape(skirt);
	CHECK_FALSE(f.SaveDerived("Ignored.nif").empty());
}

TEST_CASE("A copy of a project with the same NIF file becomes an add-on of it", "[OutfitProject]") {
	// Issue #626: the copy only added sliders, but saved everything into the original's .osd file
	DerivedProjectFixture f(false);
	std::string baseFile = (f.projectFolder.path / "SliderSets" / "A.osp").u8string();

	NonInteractiveHost copyHost;
	OutfitProject copy{f.skeleton, &copyHost, false};
	REQUIRE(copy.LoadFromSliderSet(baseFile, "A") == 0);
	REQUIRE(copy.ReloadReferenceShape() == 0);
	copy.AddEmptySlider("Extra");
	NiShape* skirt = copy.GetWorkNif()->FindBlockByName<NiShape>("Skirt");
	copy.SetSliderFromDiff("Extra", skirt, TargetDataDiffs{{0, Vector3(1.0f, 0.0f, 0.0f)}});

	wxFileName copyFile(wxString::FromUTF8((f.projectFolder.path / "SliderSets" / "Derived.osp").u8string()));
	REQUIRE(copy.Save(copyFile, "B", "Shared", "Shared.nif", "meshes", "B", false, true, false, false, "", "").empty());
	CHECK(f.DataNames("Shared.osd") == std::set<std::string>{"BodyGrow", "SkirtGrow", "SkirtExtra"});

	CHECK(copy.BaseGeometryMatches(baseFile, "A"));
	REQUIRE(copy.SetBaseProject(baseFile, "A", true));
	CHECK(copy.SliderFromBase("Grow"));
	CHECK_FALSE(copy.SliderFromBase("Extra"));
	REQUIRE(copy.Save(copyFile, "B", "Shared", "Shared.nif", "meshes", "B", false, true, false, false, "", "").empty());
	CHECK(f.DataNames("B.osd") == std::set<std::string>{"SkirtExtra"});

	SliderSetFile savedFile(copyFile.GetFullPath().ToUTF8().data());
	CHECK(savedFile.IsAddOn("B"));
	SliderSet saved;
	REQUIRE(savedFile.GetSet("B", saved) == 0);
	CHECK(saved.GetResolveStatus().baseFound);
	CHECK(saved["Grow"].bInherited);
	CHECK(FindDataFile(saved, "Grow", "Skirt")->bInherited);
	CHECK_FALSE(FindDataFile(saved, "Extra", "Skirt")->bInherited);

	// The original no longer keeps data for the copy
	REQUIRE(f.Save().empty());
	CHECK(f.DataNames("Shared.osd") == std::set<std::string>{"BodyGrow", "SkirtGrow"});
}

TEST_CASE("Clearing the base project makes an add-on a project of its own", "[OutfitProject]") {
	DerivedProjectFixture f(true);
	f.derived.ClearBaseProject();
	CHECK_FALSE(f.derived.SliderFromBase("Grow"));
	CHECK(f.derived.mBaseFile == "A Extra.nif");

	REQUIRE(f.SaveDerived(f.derived.mBaseFile.ToUTF8().data()).empty());
	CHECK(std::filesystem::exists(f.DataPath("A Extra.nif")));
	CHECK(f.DataNames("A Extra.osd") == std::set<std::string>{"BodyGrow", "SkirtGrow"});

	SliderSetFile file((f.projectFolder.path / "SliderSets" / "Derived.osp").u8string());
	CHECK_FALSE(file.IsAddOn("A Extra"));
	SliderSet saved = f.LoadSaved("A Extra");
	CHECK_FALSE(saved.HasBaseProject());
	CHECK_FALSE(saved["Grow"].bInherited);
}

TEST_CASE("BodySlide conforms add-on sliders like Outfit Studio does", "[OutfitProject]") {
	ProjectFixture f;

	// A morph that differs per vertex, so that the weighting of the nearest vertices matters
	std::vector<Vector3> bodyVerts;
	f.project.GetWorkNif()->GetVertsForShape(f.body, bodyVerts);
	TargetDataDiffs grow;
	for (uint16_t i = 0; i < bodyVerts.size(); i++)
		grow[i] = Vector3(0.1f * bodyVerts[i].x, 0.0f, 0.5f + 0.2f * bodyVerts[i].y * bodyVerts[i].y);
	f.project.SetSliderFromDiff("Grow", f.body, grow);

	REQUIRE(f.ops.ConformSliders({f.skirt}, ConformOptions()).ok);
	std::vector<Vector3> expected;
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", expected).ok);

	// BodySlide has the body and the outfit in NIF files of their own
	NifFile bodyNif;
	NifFile skirtNif;
	REQUIRE(bodyNif.Load(f.folder.path / "Body.nif") == 0);
	REQUIRE(skirtNif.Load(f.folder.path / "Skirt.nif") == 0);
	AnimInfo bodyAnim(f.skeleton);
	AnimInfo skirtAnim(f.skeleton);
	LoadConformAnim(bodyAnim, bodyNif);
	LoadConformAnim(skirtAnim, skirtNif);

	DiffDataSets bodyDiffs;
	bodyDiffs.LoadSet("BodyGrow", "Body", grow);

	auto results = ConformShapesData(bodyNif, bodyNif.FindBlockByName<NiShape>("Body"), bodyAnim, bodyDiffs, skirtNif, skirtAnim, {"Skirt"}, {{"Grow", "BodyGrow"}});
	REQUIRE(results.count("Skirt"));
	const TargetDataDiffs& conformed = results["Skirt"]["Grow"];

	REQUIRE(expected.size() == f.skirt->GetNumVertices());
	for (uint16_t i = 0; i < expected.size(); i++) {
		auto diff = conformed.find(i);
		Vector3 actual = diff != conformed.end() ? diff->second : Vector3();
		CHECK(actual.x == Catch::Approx(expected[i].x).margin(1e-5));
		CHECK(actual.y == Catch::Approx(expected[i].y).margin(1e-5));
		CHECK(actual.z == Catch::Approx(expected[i].z).margin(1e-5));
	}
}

namespace {
// Saves an add-on "<base> Extra" of the saved fixture project <base> with an "Extra" slider that moves the body up by <up>
std::string SaveBodyAddOn(SavedProjectFixture& f, const std::string& baseName = "A", float up = 2.0f) {
	const std::string addOnName = baseName + " Extra";
	const std::string setsPath = (f.projectFolder.path / "SliderSets" / (baseName + ".osp")).u8string();
	SliderSetFile baseFile(setsPath);
	REQUIRE_FALSE(baseFile.fail());
	SliderSet base;
	REQUIRE(baseFile.GetSet(baseName, base) == 0);

	SliderSet addOn;
	addOn.SetName(addOnName);
	addOn.SetProjectID(SliderSet::GenerateProjectID());
	addOn.SetDataFolder(base.GetDefaultDataFolder());
	addOn.SetInputFile(base.GetInputFile());
	addOn.SetOutputPath(base.GetOutputPath());
	addOn.SetOutputFile(base.GetOutputFile());
	addOn.SetAddOn(true);
	addOn.SetSliderDataFile(addOnName + ".osd");
	addOn.SetBaseProject("", baseName, base.GetProjectID());
	for (auto shape = base.ShapesBegin(); shape != base.ShapesEnd(); ++shape)
		addOn.AddShapeTarget(shape->first, shape->second.targetShape);
	addOn[addOn.CreateSlider("Extra")].AddDataFile("Body", "BodyExtra", addOnName + ".osd" + std::string(PathSepStr) + "BodyExtra");

	SliderSetFile file;
	file.New((f.projectFolder.path / "SliderSets" / (addOnName + ".osp")).u8string());
	file.UpdateSet(addOn);
	REQUIRE(file.Save());

	OSDataFile osd;
	TargetDataDiffs extra;
	for (uint16_t i = 0; i < f.body->GetNumVertices(); i++)
		extra[i] = Vector3(0.0f, 0.0f, up);
	osd.SetDataDiff("BodyExtra", extra);
	REQUIRE(osd.Write(f.DataPath(addOnName + ".osd").u8string()));
	return addOn.GetProjectID();
}
} // namespace

TEST_CASE("Loading a reference can load the sliders of its add-ons", "[OutfitProject]") {
	SavedProjectFixture f;
	REQUIRE(f.Save().empty());
	const std::string addOnID = SaveBodyAddOn(f);

	ReferenceSource source;
	source.file = (f.projectFolder.path / "SliderSets" / "A.osp").u8string();
	source.set = "A";
	source.shape = "Body";
	source.mergeSliders = true;
	source.mergeZaps = true;
	source.loadAddOns = true;

	std::vector<std::string> addOnSliders;
	REQUIRE(f.ops.LoadReference(source, &addOnSliders).ok);
	f.host.BuildMeshes();
	CHECK(addOnSliders == std::vector<std::string>{"Extra"});
	REQUIRE(f.project.ValidSlider("Extra"));
	CHECK(f.project.activeSet["Extra"].addOnName == "A Extra");
	CHECK(f.project.activeSet["Extra"].addOnID == addOnID);

	NiShape* body = f.project.GetBaseShape();
	REQUIRE(body);
	std::vector<Vector3> deltas;
	REQUIRE(f.ops.GetSliderDeltas(body, "Extra", deltas).ok);
	CHECK(deltas[0].z == Catch::Approx(2.0f));

	// Conformed and saved, the slider still needs its add-on
	NiShape* skirt = f.project.GetWorkNif()->FindBlockByName<NiShape>("Skirt");
	REQUIRE(skirt);
	REQUIRE(f.ops.ConformSliders({skirt}, ConformOptions()).ok);
	REQUIRE(f.ops.GetSliderDeltas(skirt, "Extra", deltas).ok);
	CHECK(deltas[0].z == Catch::Approx(2.0f).margin(1e-4));

	REQUIRE(f.Save("B", "B.nif").empty());
	SliderSetFile savedFile((f.projectFolder.path / "SliderSets" / "B.osp").u8string());
	SliderSet saved;
	REQUIRE(savedFile.GetSet("B", saved) == 0);
	CHECK(saved["Extra"].addOnName == "A Extra");
	CHECK(saved["Extra"].addOnID == addOnID);
	CHECK_FALSE(saved["Grow"].NeedsAddOn());
}

TEST_CASE("Loading the add-ons of another reference merges sliders the outfit already has", "[OutfitProject]") {
	SavedProjectFixture f;

	// Two bodies, each with an add-on that has a slider of the same name
	REQUIRE(f.Save("C", "Shared.nif").empty());
	REQUIRE(f.Save().empty());
	const std::string addOnA = SaveBodyAddOn(f, "A", 2.0f);
	const std::string addOnC = SaveBodyAddOn(f, "C", 3.0f);

	ReferenceSource source;
	source.file = (f.projectFolder.path / "SliderSets" / "A.osp").u8string();
	source.set = "A";
	source.shape = "Body";
	source.mergeSliders = true;
	source.mergeZaps = true;
	source.loadAddOns = true;
	REQUIRE(f.ops.LoadReference(source).ok);
	f.host.BuildMeshes();

	NiShape* skirt = f.project.GetWorkNif()->FindBlockByName<NiShape>("Skirt");
	REQUIRE(skirt);
	REQUIRE(f.ops.ConformSliders({skirt}, ConformOptions()).ok);
	std::vector<Vector3> deltas;
	REQUIRE(f.ops.GetSliderDeltas(skirt, "Extra", deltas).ok);
	CHECK(deltas[0].z == Catch::Approx(2.0f).margin(1e-4));

	// The other body replaces the reference, the outfit keeps its sliders
	f.project.DeleteShape(f.project.GetBaseShape());
	source.file = (f.projectFolder.path / "SliderSets" / "C.osp").u8string();
	source.set = "C";
	std::vector<std::string> addOnSliders;
	REQUIRE(f.ops.LoadReference(source, &addOnSliders).ok);
	f.host.BuildMeshes();
	CHECK(addOnSliders == std::vector<std::string>{"Extra"});

	NiShape* body = f.project.GetBaseShape();
	REQUIRE(body);
	REQUIRE(f.ops.GetSliderDeltas(body, "Extra", deltas).ok);
	CHECK(deltas[0].z == Catch::Approx(3.0f));

	// The conformed data of the outfit stays, and the slider now needs the add-on of the new reference
	REQUIRE(f.ops.GetSliderDeltas(skirt, "Extra", deltas).ok);
	CHECK(deltas[0].z == Catch::Approx(2.0f).margin(1e-4));

	const SliderData& extra = f.project.activeSet["Extra"];
	CHECK(extra.addOnName == "C Extra");
	CHECK(extra.addOnID == addOnC);
	CHECK(std::count_if(extra.dataFiles.begin(), extra.dataFiles.end(), [](const DiffInfo& df) { return df.targetName == "Body"; }) == 1);
	CHECK(addOnA != addOnC);
}

TEST_CASE("The reference keeps its data folders when it's unset and set again", "[OutfitProject]") {
	SavedProjectFixture f;
	REQUIRE(f.Save().empty());

	// Bodies like CBBE have a target that isn't the shape's name, which unsetting the reference renames, and data
	// names can be other than the target and slider name
	const auto bodyCase = GENERATE(std::make_pair(std::string("Body"), std::string("BodyGrow")),
								   std::make_pair(std::string("BaseShape"), std::string("BaseShapeGrow")),
								   std::make_pair(std::string("BaseShape"), std::string("BodyGrowth")));
	const std::string bodyTarget = bodyCase.first;
	const std::string bodyData = bodyCase.second;
	if (bodyTarget != "Body") {
		SliderSet body;
		body.SetName("A");
		body.SetDataFolder("Shared");
		body.SetInputFile("Shared.nif");
		body.AddShapeTarget("Body", bodyTarget);
		body[body.CreateSlider("Grow")].AddDataFile(bodyTarget, bodyData, "Shared.osd" + std::string(PathSepStr) + bodyData);

		SliderSetFile bodyFile;
		bodyFile.New((f.projectFolder.path / "SliderSets" / "A.osp").u8string());
		bodyFile.UpdateSet(body);
		REQUIRE(bodyFile.Save());

		OSDataFile osd;
		REQUIRE(osd.Read(f.DataPath("Shared.osd").u8string()));
		auto* grow = osd.GetDataDiff("BodyGrow");
		REQUIRE((grow && *grow));
		const TargetDataDiffs growDiffs = **grow;
		osd.SetDataDiff(bodyData, growDiffs);
		REQUIRE(osd.Write(f.DataPath("Shared.osd").u8string()));
	}

	// An outfit in a data folder of its own, saved without a reference
	const std::string outfitFile = (f.projectFolder.path / "SliderSets" / "B.osp").u8string();
	auto saveOutfit = [&](OutfitProject& project, bool copyRef) {
		return project.Save(wxFileName(wxString::FromUTF8(outfitFile)), "B", "Outfit", "B.nif", "meshes", "B", false, copyRef, false, false, "", "");
	};
	f.project.DeleteShape(f.body);
	REQUIRE(saveOutfit(f.project, false).empty());

	// The body loaded as reference has its data in the body's folder
	NonInteractiveHost host;
	OutfitProject outfit{f.skeleton, &host, false};
	REQUIRE(outfit.LoadFromSliderSet(outfitFile, "B") == 0);
	REQUIRE(outfit.LoadReference((f.projectFolder.path / "SliderSets" / "A.osp").u8string(), "A", "Body", false, false, true) == 0);
	NiShape* body = outfit.GetBaseShape();
	REQUIRE(body);

	auto checkSaved = [&]() {
		SliderSetFile file(outfitFile);
		SliderSet saved;
		REQUIRE(file.GetSet("B", saved) == 0);

		// Add-ons of the body know the shape by the body's target
		CHECK(saved.ShapeToTarget("Body") == bodyTarget);
		std::vector<std::string> folders = saved.GetShapeDataFolders("Body");
		CHECK(std::find(folders.begin(), folders.end(), "Shared") != folders.end());

		const std::string dataName = saved["Grow"].TargetDataName(saved.ShapeToTarget("Body"));
		const DiffInfo* data = saved["Grow"].GetDataFile(dataName);
		REQUIRE(data);
		CHECK_FALSE(data->bLocal);

		saved.SetBaseDataPath((f.projectFolder.path / "ShapeData").u8string());
		DiffDataSets diffs;
		saved.LoadSetDiffData(diffs, "Body");
		TargetDataDiffs* grow = diffs.GetDiffSet(dataName);
		REQUIRE(grow);
		CHECK((*grow)[0].z == Catch::Approx(1.0f));
		return saved;
	};

	REQUIRE(saveOutfit(outfit, true).empty());
	checkSaved();

	EditorState editor;
	ProjectOperations ops{outfit, editor};
	auto checkMorph = [&]() {
		std::vector<Vector3> deltas;
		REQUIRE(ops.GetSliderDeltas(body, "Grow", deltas).ok);
		REQUIRE(!deltas.empty());
		CHECK(deltas[0].z == Catch::Approx(1.0f));
	};

	// Unset, the body is a shape of the outfit that still has the body's data
	outfit.SetBaseShape(nullptr);
	checkMorph();
	REQUIRE(saveOutfit(outfit, true).empty());
	CHECK(checkSaved().GetReferenceProjectName().empty());

	// Set again, it is the body's reference shape again, with none of its data left as outfit data
	outfit.SetBaseShape(body);
	checkMorph();
	CHECK(outfit.morpher.GetResultDiffSize(bodyTarget, "Grow") == 0);
	REQUIRE(saveOutfit(outfit, true).empty());
	SliderSet saved = checkSaved();
	CHECK(saved.GetReferenceProjectName() == "A");
	CHECK(saved.GetReferenceShapeName() == "Body");

	// Another shape as reference for a while, as for weight copies
	outfit.SetBaseShape(outfit.GetWorkNif()->FindBlockByName<NiShape>("Skirt"));
	outfit.SetBaseShape(body);
	REQUIRE(saveOutfit(outfit, true).empty());
	CHECK(checkSaved().GetReferenceProjectName() == "A");

	// The saved outfit loads with the body's data
	NonInteractiveHost loadedHost;
	OutfitProject loaded{f.skeleton, &loadedHost, false};
	REQUIRE(loaded.LoadFromSliderSet(outfitFile, "B") == 0);
	REQUIRE(loaded.ReloadReferenceShape() == 0);
	REQUIRE(loaded.GetBaseShape());
	CHECK(loaded.GetReferenceProjectName() == "A");
	const std::string loadedData = loaded.activeSet["Grow"].TargetDataName(loaded.ShapeToTarget("Body"));
	TargetDataDiffs* loadedGrow = loaded.baseDiffData.GetDiffSet(loadedData);
	REQUIRE(loadedGrow);
	CHECK((*loadedGrow)[0].z == Catch::Approx(1.0f));
}

namespace {
// The data of a slider for a shape of a saved set, as BodySlide finds it
std::unique_ptr<TargetDataDiffs> SavedSliderData(SavedProjectFixture& f, const std::string& setName, const std::string& sliderName, const std::string& shapeName) {
	SliderSetFile file((f.projectFolder.path / "SliderSets" / (setName + ".osp")).u8string());
	SliderSet saved;
	REQUIRE(file.GetSet(setName, saved) == 0);
	REQUIRE(saved.SliderExists(sliderName));
	saved.SetBaseDataPath((f.projectFolder.path / "ShapeData").u8string());

	DiffDataSets diffs;
	saved.LoadSetDiffData(diffs, shapeName);
	TargetDataDiffs* data = diffs.GetDiffSet(saved[sliderName].TargetDataName(saved.ShapeToTarget(shapeName)));
	return data ? std::make_unique<TargetDataDiffs>(*data) : nullptr;
}

TargetDataDiffs SkirtDiff(SavedProjectFixture& f, float z) {
	TargetDataDiffs diff;
	for (uint16_t i = 0; i < f.skirt->GetNumVertices(); i++)
		diff[i] = Vector3(0.0f, 0.0f, z);
	return diff;
}
} // namespace

TEST_CASE("After saving as another project, saving again writes the new project's files", "[OutfitProject]") {
	SavedProjectFixture f;
	f.project.SetSliderFromDiff("Grow", f.skirt, SkirtDiff(f, 0.5f));
	REQUIRE(f.Save().empty());

	// Another data folder, or another NIF and .osd file in the same one
	const std::string dataFolder = GENERATE(std::string("Other"), std::string("Shared"));
	auto saveAs = [&]() {
		wxFileName setFile(wxString::FromUTF8((f.projectFolder.path / "SliderSets" / "C.osp").u8string()));
		return f.project.Save(setFile, "C", wxString::FromUTF8(dataFolder), "Other.nif", "meshes", "C", false, true, false, false, "", "");
	};
	REQUIRE(saveAs().empty());

	f.project.SetSliderFromDiff("Grow", f.skirt, SkirtDiff(f, 0.75f));
	REQUIRE(saveAs().empty());

	auto skirt = SavedSliderData(f, "C", "Grow", "Skirt");
	REQUIRE(skirt);
	CHECK((*skirt)[0].z == Catch::Approx(0.75f));
	auto body = SavedSliderData(f, "C", "Grow", "Body");
	REQUIRE(body);
	CHECK((*body)[0].z == Catch::Approx(1.0f));

	// The first project keeps what it had
	auto firstSkirt = SavedSliderData(f, "A", "Grow", "Skirt");
	REQUIRE(firstSkirt);
	CHECK((*firstSkirt)[0].z == Catch::Approx(0.5f));
}

TEST_CASE("Saving without a reference keeps the choice to copy one", "[OutfitProject]") {
	SavedProjectFixture f;
	auto saveAs = [&](bool copyRef) {
		wxFileName setFile(wxString::FromUTF8((f.projectFolder.path / "SliderSets" / "C.osp").u8string()));
		return f.project.Save(setFile, "C", "Other", "Other.nif", "meshes", "C", false, copyRef, false, false, "", "");
	};

	// Without a reference the save dialog can't copy one
	NiShape* body = f.project.GetBaseShape();
	REQUIRE(body);
	f.project.SetBaseShape(nullptr);
	REQUIRE(saveAs(false).empty());
	CHECK(f.project.mCopyRef);

	// With a reference, the choice is remembered for the next save
	f.project.SetBaseShape(body);
	REQUIRE(saveAs(false).empty());
	CHECK_FALSE(f.project.mCopyRef);
}

TEST_CASE("After saving into another data folder, a body loaded as reference keeps its own folder", "[OutfitProject]") {
	SavedProjectFixture f;
	REQUIRE(f.Save().empty());

	// The same project, without the body, saved as an outfit in a folder of its own
	const std::string outfitFile = (f.projectFolder.path / "SliderSets" / "B.osp").u8string();
	auto saveOutfit = [&](bool copyRef) {
		return f.project.Save(wxFileName(wxString::FromUTF8(outfitFile)), "B", "Outfit", "B.nif", "meshes", "B", false, copyRef, false, false, "", "");
	};
	f.project.DeleteShape(f.body);
	REQUIRE(saveOutfit(false).empty());

	REQUIRE(f.project.LoadReference((f.projectFolder.path / "SliderSets" / "A.osp").u8string(), "A", "Body", false, false, true) == 0);
	CHECK(f.project.activeSet.GetDefaultDataFolder() == "Outfit");

	auto checkSaved = [&]() {
		SliderSetFile file(outfitFile);
		SliderSet saved;
		REQUIRE(file.GetSet("B", saved) == 0);
		std::vector<std::string> folders = saved.GetShapeDataFolders("Body");
		CHECK(std::find(folders.begin(), folders.end(), "Shared") != folders.end());
		const DiffInfo* data = saved["Grow"].GetDataFile(saved["Grow"].TargetDataName("Body"));
		REQUIRE(data);
		CHECK_FALSE(data->bLocal);

		auto body = SavedSliderData(f, "B", "Grow", "Body");
		REQUIRE(body);
		CHECK((*body)[0].z == Catch::Approx(1.0f));
	};

	REQUIRE(saveOutfit(true).empty());
	checkSaved();

	// As an outfit shape, the body's data is still the body's
	f.project.SetBaseShape(nullptr);
	REQUIRE(saveOutfit(true).empty());
	checkSaved();
}

TEST_CASE("A reference that isn't saved into another data folder keeps finding its data", "[OutfitProject]") {
	SavedProjectFixture f;
	REQUIRE(f.Save().empty());

	// The body of the same folder as reference, so its data has no folder of its own
	REQUIRE(f.project.LoadReference((f.projectFolder.path / "SliderSets" / "A.osp").u8string(), "A", "Body", false, false, true) == 0);

	const std::string outfitFile = (f.projectFolder.path / "SliderSets" / "B.osp").u8string();
	auto saveOutfit = [&](bool copyRef) {
		return f.project.Save(wxFileName(wxString::FromUTF8(outfitFile)), "B", "Outfit", "B.nif", "meshes", "B", false, copyRef, false, false, "", "");
	};
	REQUIRE(saveOutfit(false).empty());
	REQUIRE(saveOutfit(true).empty());

	SliderSetFile file(outfitFile);
	SliderSet saved;
	REQUIRE(file.GetSet("B", saved) == 0);
	std::vector<std::string> folders = saved.GetShapeDataFolders("Body");
	CHECK(std::find(folders.begin(), folders.end(), "Shared") != folders.end());

	auto body = SavedSliderData(f, "B", "Grow", "Body");
	REQUIRE(body);
	CHECK((*body)[0].z == Catch::Approx(1.0f));
}

TEST_CASE("An add-on of an outfit can load a reference with add-ons and save", "[OutfitProject]") {
	DerivedProjectFixture f(true);
	SaveBodyAddOn(f);

	EditorState editor;
	ProjectOperations ops{f.derived, editor};

	ReferenceSource source;
	source.file = (f.projectFolder.path / "SliderSets" / "A.osp").u8string();
	source.set = "A";
	source.shape = "Body";
	source.mergeSliders = true;
	source.mergeZaps = true;
	source.appendNewSliders = false;
	source.loadAddOns = true;
	REQUIRE(ops.LoadReference(source).ok);

	// Only the add-on slider stays shown, so that conforming leaves the inherited sliders alone
	REQUIRE(f.derived.ValidSlider("Extra"));
	CHECK(f.derived.SliderShow("Extra"));
	CHECK_FALSE(f.derived.SliderShow("Grow"));

	// Loading the reference isn't a change to the base project's shapes
	REQUIRE(f.SaveDerived("Ignored.nif").empty());
	SliderSet saved = f.LoadSaved("A Extra");
	CHECK(saved.IsAddOn());
	CHECK(saved["Extra"].addOnName == "A Extra");

	// A reference of another body replaces the base project's one, which isn't a change either
	REQUIRE(f.derived.LoadReferenceNif(WriteGridNif(f.folder.path, "Other.nif", "OtherBody", 8, 0.0f), "OtherBody", true, true) == 0);
	CHECK(f.SaveDerived("Ignored.nif").empty());

	// Changed outfit shapes still can't be saved with an add-on
	f.derived.DeleteShape(f.DerivedShape("Skirt"));
	CHECK_FALSE(f.SaveDerived("Ignored.nif").empty());
}

namespace {
// A chain prefix0 <- prefix1 <- ... <- prefix<count>, starting off the center line
void AddBoneChain(OutfitProject& project, const std::string& prefix, int count) {
	nifly::MatTransform root;
	root.translation = Vector3(5.0f, 0.0f, 100.0f);
	project.AddCustomBoneRef(prefix + "0", "", root);
	for (int i = 1; i <= count; i++) {
		nifly::MatTransform link;
		link.translation = Vector3(1.0f, 0.5f, -10.0f);
		link.rotation = nifly::RotVecToMat(Vector3(0.1f * i, 0.2f, -0.3f));
		project.AddCustomBoneRef(prefix + std::to_string(i), prefix + std::to_string(i - 1), link);
	}
}
} // namespace

namespace {
// A strip weighted to the second bone of a chain Strand 1 <- Strand 2, whose first bone is at x and second length below it
std::string WriteChainNif(const std::filesystem::path& dir,
						  const std::string& fileName,
						  const std::string& shapeName,
						  float x,
						  float length,
						  const std::string& secondBone = "Strand 2",
						  bool nameTwice = false) {
	std::vector<Vector3> verts;
	std::vector<Triangle> tris;
	std::vector<Vector2> uvs;
	MakeGrid(2, 10.0f, 0.0f, verts, tris, uvs);

	NifFile nif;
	nif.Create(nifly::NiVersion::getSSE());
	NiShape* shape = nif.CreateShapeFromData(shapeName, &verts, &tris, &uvs);
	REQUIRE(shape);

	nifly::MatTransform top, below;
	top.translation = Vector3(x, 0.0f, 100.0f);
	below.translation = Vector3(0.0f, 0.0f, -length);
	nifly::NiNode* first = nif.AddNode("Strand 1", top);
	nifly::NiNode* second = nif.AddNode(secondBone, below, first);
	if (nameTwice)
		nif.AddNode("Strand 1", top);

	nif.CreateSkinning(shape);
	std::vector<int> bones{static_cast<int>(nif.GetBlockID(second))};
	nif.SetShapeBoneIDList(shape, bones);
	for (uint16_t v = 0; v < verts.size(); v++) {
		std::vector<uint8_t> ids{0};
		std::vector<float> weights{1.0f};
		nif.SetShapeVertWeights(shapeName, v, ids, weights);
	}
	nifly::MatTransform skinToBone;
	skinToBone.translation = Vector3(-x, 0.0f, length - 100.0f);
	nif.SetShapeTransformSkinToBone(shape, 0, skinToBone);
	nif.UpdateSkinPartitions(shape);

	std::filesystem::create_directories(dir);
	auto path = dir / fileName;
	REQUIRE(nif.Save(path) == 0);
	return path.string();
}
} // namespace

TEST_CASE("Bones left from an earlier file are placed as in the next one", "[OutfitProject][bones]") {
	TargetGameScope targetGame{SKYRIMSE};
	TempFolder folder;
	AnimSkeleton skeleton;
	const std::string a = WriteChainNif(folder.path, "A.nif", "StripA", 1.0f, 10.0f);
	const std::string b = WriteChainNif(folder.path, "B.nif", "StripB", 7.0f, 25.0f);

	{
		MeshHost host;
		OutfitProject first(skeleton, &host, false);
		host.project = &first;
		REQUIRE(first.ImportNIF(a, false) == 0);
		REQUIRE(skeleton.GetBonePtr("Strand 2"));
		CHECK(skeleton.GetBonePtr("Strand 2")->xformToGlobal.translation.IsNearlyEqualTo(Vector3(1.0f, 0.0f, 90.0f)));

		// What clearing the project does, e.g. before another file is imported
		first.ClearReference();
		first.ClearOutfit();
		REQUIRE(skeleton.GetBonePtr("Strand 2"));
		REQUIRE(skeleton.GetBoneRefCount("Strand 2") == 0);
	}

	SECTION("The next file brings its own bones") {
		MeshHost host;
		OutfitProject second(skeleton, &host, false);
		host.project = &second;
		REQUIRE(second.ImportNIF(b, false) == 0);
		CHECK(skeleton.GetBonePtr("Strand 1")->xformToGlobal.translation.IsNearlyEqualTo(Vector3(7.0f, 0.0f, 100.0f)));
		CHECK(skeleton.GetBonePtr("Strand 2")->xformToGlobal.translation.IsNearlyEqualTo(Vector3(7.0f, 0.0f, 75.0f)));

		// What the export writes
		REQUIRE(second.GetWorkAnim()->WriteToNif(second.GetWorkNif()));
		nifly::MatTransform node;
		REQUIRE(second.GetWorkNif()->GetNodeTransformToGlobal("Strand 2", node));
		CHECK(node.translation.IsNearlyEqualTo(Vector3(7.0f, 0.0f, 75.0f)));
	}
	SECTION("A new bone hangs from the bone of its file") {
		const std::string c = WriteChainNif(folder.path, "C.nif", "StripC", 7.0f, 25.0f, "Strand 2 New");
		MeshHost host;
		OutfitProject second(skeleton, &host, false);
		host.project = &second;
		REQUIRE(second.ImportNIF(c, false) == 0);
		CHECK(skeleton.GetBonePtr("Strand 1")->xformToGlobal.translation.IsNearlyEqualTo(Vector3(7.0f, 0.0f, 100.0f)));
		CHECK(skeleton.GetBonePtr("Strand 2 New")->xformToGlobal.translation.IsNearlyEqualTo(Vector3(7.0f, 0.0f, 75.0f)));
	}
	SECTION("The outfit is replaced while the reference stays") {
		MeshHost host;
		OutfitProject second(skeleton, &host, false);
		host.project = &second;
		REQUIRE(second.LoadReferenceNif(WriteGridNif(folder.path, "Body.nif", "Body", 4, 0.0f), "Body") == 0);
		REQUIRE(second.ImportNIF(a, false) == 0);
		CHECK(skeleton.GetBonePtr("Strand 2")->xformToGlobal.translation.IsNearlyEqualTo(Vector3(1.0f, 0.0f, 90.0f)));
		REQUIRE(second.ImportNIF(b, true) == 0);
		CHECK(skeleton.GetBonePtr("Strand 1")->xformToGlobal.translation.IsNearlyEqualTo(Vector3(7.0f, 0.0f, 100.0f)));
		CHECK(skeleton.GetBonePtr("Strand 2")->xformToGlobal.translation.IsNearlyEqualTo(Vector3(7.0f, 0.0f, 75.0f)));
		REQUIRE(second.GetWorkAnim()->WriteToNif(second.GetWorkNif()));
		nifly::MatTransform node;
		REQUIRE(second.GetWorkNif()->GetNodeTransformToGlobal("Strand 2", node));
		CHECK(node.translation.IsNearlyEqualTo(Vector3(7.0f, 0.0f, 75.0f)));
	}
	SECTION("The outfit is replaced without a reference") {
		const bool nameTwice = GENERATE(false, true);
		const std::string d = WriteChainNif(folder.path, "D.nif", "StripD", 7.0f, 25.0f, "Strand 2", nameTwice);
		MeshHost host;
		OutfitProject second(skeleton, &host, false);
		host.project = &second;
		REQUIRE(second.ImportNIF(a, false) == 0);
		const nifly::NiNode* root = second.GetWorkNif()->GetRootNode();
		const std::string rootName = root->name.get();
		REQUIRE(second.ImportNIF(d, true) == 0);
		REQUIRE(second.GetWorkNif()->GetRootNode());
		CHECK(second.GetWorkNif()->GetRootNode()->name.get() == rootName);
		CHECK(second.GetWorkAnim()->shapeBones["StripD"] == std::vector<std::string>{"Strand 2"});
		CHECK(second.GetWorkAnim()->HasWeights("StripD", "Strand 2"));
		CHECK(skeleton.GetBonePtr("Strand 2")->xformToGlobal.translation.IsNearlyEqualTo(Vector3(7.0f, 0.0f, 75.0f)));
		NiShape* shape = second.GetWorkNif()->FindBlockByName<NiShape>("StripD");
		REQUIRE(shape);
		CHECK(second.GetWorkNif()->GetParentNode(shape) == second.GetWorkNif()->GetRootNode());
	}
	SECTION("Comparing with another project leaves the bones alone") {
		ProjectPathScope projectPath{folder.path};
		std::filesystem::create_directories(folder.path / "SliderSets");
		WriteChainNif(folder.path / "ShapeData" / "Other", "Other.nif", "StripA", 7.0f, 25.0f);
		const std::string setFile = (folder.path / "SliderSets" / "Other.osp").u8string();
		{
			SliderSet other;
			other.SetName("Other");
			other.SetDataFolder("Other");
			other.SetInputFile("Other.nif");
			other.AddShapeTarget("StripA", "StripA");
			SliderSetFile otherFile;
			otherFile.New(setFile);
			otherFile.UpdateSet(other);
			REQUIRE(otherFile.Save());
		}

		MeshHost host;
		OutfitProject second(skeleton, &host, false);
		host.project = &second;
		REQUIRE(second.ImportNIF(a, false) == 0);
		const int uses = skeleton.GetBoneRefCount("Strand 2");
		EditorState editor;
		ProjectOperations ops{second, editor};
		ProjectComparison comparison;

		REQUIRE(ops.CompareToProject(setFile, "Other", {}, comparison).ok);
		CHECK_FALSE(comparison.weights.empty());
		CHECK(skeleton.GetBoneRefCount("Strand 2") == uses);

		// Also while a deleted shape can come back
		NiShape* shape = second.GetWorkNif()->FindBlockByName<NiShape>("StripA");
		UndoStateShapeDelete state;
		second.CaptureShapeDeleteState(shape, state);
		second.DeleteShape(shape);
		REQUIRE(ops.CompareToProject(setFile, "Other", {}, comparison).ok);
		CHECK(skeleton.GetBoneRefCount("Strand 2") == 0);
		REQUIRE(second.RestoreDeletedShape(state));
		CHECK(skeleton.GetBonePtr("Strand 2")->xformToGlobal.translation.IsNearlyEqualTo(Vector3(1.0f, 0.0f, 90.0f)));

		// The next file still brings its own bones
		second.ClearReference();
		second.ClearOutfit();
		REQUIRE(second.ImportNIF(b, false) == 0);
		CHECK(skeleton.GetBonePtr("Strand 2")->xformToGlobal.translation.IsNearlyEqualTo(Vector3(7.0f, 0.0f, 75.0f)));
	}
	SECTION("Bones a shape of the project uses stay where they are") {
		MeshHost host;
		OutfitProject second(skeleton, &host, false);
		host.project = &second;
		REQUIRE(second.ImportNIF(a, false) == 0);
		REQUIRE(second.ImportNIF(b, false) == 0);
		CHECK(skeleton.GetBonePtr("Strand 1")->xformToGlobal.translation.IsNearlyEqualTo(Vector3(1.0f, 0.0f, 100.0f)));
		CHECK(skeleton.GetBonePtr("Strand 2")->xformToGlobal.translation.IsNearlyEqualTo(Vector3(1.0f, 0.0f, 90.0f)));
	}
	SECTION("Undoing a deleted shape keeps the bones the user moved") {
		MeshHost host;
		OutfitProject second(skeleton, &host, false);
		host.project = &second;
		REQUIRE(second.ImportNIF(a, false) == 0);
		nifly::MatTransform moved;
		moved.translation = Vector3(3.0f, 0.0f, 100.0f);
		skeleton.GetBonePtr("Strand 1")->SetTransformBoneToParent(moved);

		NiShape* shape = second.GetWorkNif()->FindBlockByName<NiShape>("StripA");
		UndoStateShapeDelete state;
		second.CaptureShapeDeleteState(shape, state);
		second.DeleteShape(shape);
		REQUIRE(second.RestoreDeletedShape(state));
		CHECK(skeleton.GetBonePtr("Strand 1")->xformToGlobal.translation.IsNearlyEqualTo(Vector3(3.0f, 0.0f, 100.0f)));
	}
}

TEST_CASE("Duplicated bone chains keep their hierarchy and numbering", "[OutfitProject][bones]") {
	ProjectFixture f;
	AnimSkeleton& skel = f.skeleton;
	AddBoneChain(f.project, "DupDress", 5);

	const std::vector<std::string> chain = {"DupDress3", "DupDress1", "DupDress2", "DupDress5", "DupDress4"};
	CHECK(f.project.NextFreeDuplicateSuffix(chain, "", "") == ".1");
	// Renamed bones need no suffix while their names are free
	CHECK(f.project.NextFreeDuplicateSuffix(chain, "Dress", "Skirt").empty());

	std::vector<std::string> newNames;
	std::string error;
	REQUIRE(f.project.DuplicateBones(chain, "", "", ".1", std::nullopt, newNames, error));
	CHECK(newNames == std::vector<std::string>{"DupDress3.1", "DupDress1.1", "DupDress2.1", "DupDress5.1", "DupDress4.1"});

	for (int i = 1; i <= 5; i++) {
		AnimBone* orig = skel.GetBonePtr("DupDress" + std::to_string(i));
		AnimBone* copy = skel.GetBonePtr("DupDress" + std::to_string(i) + ".1");
		REQUIRE(copy);
		CHECK_FALSE(copy->isStandardBone);
		CHECK(copy->xformToParent.IsNearlyEqualTo(orig->xformToParent));
		CHECK(copy->xformToGlobal.IsNearlyEqualTo(orig->xformToGlobal));
		CHECK(f.project.GetWorkAnim()->GetShapeBoneIndex("Body", copy->boneName) >= 0);
		CHECK_FALSE(f.project.GetWorkAnim()->HasWeights("Body", copy->boneName));
	}

	// The top of the copy hangs from the original's parent, the rest from the copies
	CHECK(skel.GetBonePtr("DupDress1.1")->parent == skel.GetBonePtr("DupDress0"));
	for (int i = 2; i <= 5; i++)
		CHECK(skel.GetBonePtr("DupDress" + std::to_string(i) + ".1")->parent == skel.GetBonePtr("DupDress" + std::to_string(i - 1) + ".1"));

	// The originals are left alone
	AnimBone* orig1 = skel.GetBonePtr("DupDress1");
	CHECK(orig1->parent == skel.GetBonePtr("DupDress0"));
	REQUIRE(orig1->children.size() == 1);
	CHECK(orig1->children.front() == skel.GetBonePtr("DupDress2"));

	// Names in use aren't taken again
	CHECK(f.project.NextFreeDuplicateSuffix(chain, "", "") == ".2");
	std::vector<std::string> again;
	CHECK_FALSE(f.project.DuplicateBones(chain, "", "", ".1", std::nullopt, again, error));
	CHECK_FALSE(error.empty());
	CHECK(again.empty());

	// Two bones can't get the same name, and a bone can't be duplicated twice at once
	CHECK_FALSE(f.project.DuplicateBones({"DupDress1", "DupDress2"}, "1", "2", ".9", std::nullopt, again, error));
	CHECK(skel.GetBoneRefCount("DupDress2.9") == 0);
	CHECK_FALSE(f.project.DuplicateBones({"DupDress1", "DupDress1"}, "", "", ".9", std::nullopt, again, error));
	CHECK(skel.GetBoneRefCount("DupDress1.9") == 0);

	// The chain hangs from what the top of the selection hangs from
	CHECK(f.project.DuplicateChainParents(chain) == std::set<std::string>{"DupDress0"});
	CHECK(f.project.DuplicateChainParents({"DupDress1", "DupDress3"}) == std::set<std::string>{"DupDress0", "DupDress2"});
}

TEST_CASE("Duplicated bone chains can hang from another parent", "[OutfitProject][bones]") {
	ProjectFixture f;
	AnimSkeleton& skel = f.skeleton;
	AddBoneChain(f.project, "ParChain", 3);

	// The other side's root, mirrored
	nifly::MatTransform otherRoot = skel.GetBonePtr("ParChain0")->xformToGlobal;
	otherRoot.translation.x = -otherRoot.translation.x;
	otherRoot.rotation = nifly::RotVecToMat(Vector3(0.0f, 0.0f, 0.4f));
	f.project.AddCustomBoneRef("ParChainR0", "", otherRoot);

	const std::vector<std::string> chain = {"ParChain1", "ParChain2", "ParChain3"};
	std::vector<std::string> newNames;
	std::string error;

	// Unknown parents and the copies themselves are refused
	CHECK_FALSE(f.project.DuplicateBones(chain, "Chain", "ChainR", "", std::string("NoSuchBone"), newNames, error));
	CHECK_FALSE(f.project.DuplicateBones(chain, "Chain", "ChainR", "", std::string("ParChainR2"), newNames, error));
	CHECK(skel.GetBoneRefCount("ParChainR1") == 0);

	// The copies keep their place in the skeleton under the other parent
	REQUIRE(f.project.DuplicateBones(chain, "Chain", "ChainR", "", std::string("ParChainR0"), newNames, error));
	CHECK(newNames == std::vector<std::string>{"ParChainR1", "ParChainR2", "ParChainR3"});
	CHECK(skel.GetBonePtr("ParChainR1")->parent == skel.GetBonePtr("ParChainR0"));
	CHECK(skel.GetBonePtr("ParChainR2")->parent == skel.GetBonePtr("ParChainR1"));
	for (int i = 1; i <= 3; i++) {
		const std::string n = std::to_string(i);
		CHECK(skel.GetBonePtr("ParChainR" + n)->xformToGlobal.IsNearlyEqualTo(skel.GetBonePtr("ParChain" + n)->xformToGlobal));
	}

	// Mirrored, they're the other side's chain
	f.project.MirrorBonesX(newNames);
	for (int i = 1; i <= 3; i++) {
		const std::string n = std::to_string(i);
		CHECK(skel.GetBonePtr("ParChainR" + n)->xformToGlobal.IsNearlyEqualTo(MirrorTransformX(skel.GetBonePtr("ParChain" + n)->xformToGlobal)));
	}

	// No parent at all
	REQUIRE(f.project.DuplicateBones({"ParChain2"}, "", "", ".1", std::string(), newNames, error));
	CHECK(skel.GetBonePtr("ParChain2.1")->parent == nullptr);
	CHECK(skel.GetBonePtr("ParChain2.1")->xformToGlobal.IsNearlyEqualTo(skel.GetBonePtr("ParChain2")->xformToGlobal));
}

TEST_CASE("Duplicates don't reuse bones of their own hierarchy", "[OutfitProject][bones]") {
	ProjectFixture f;
	AnimSkeleton& skel = f.skeleton;

	// A node left in the skeleton without weights, which the project bone hangs from
	nifly::MatTransform up;
	up.translation = Vector3(0.0f, 0.0f, 50.0f);
	skel.AddCustomBone("LoopHair.1").SetTransformBoneToParent(up);
	f.project.AddCustomBoneRef("LoopHair", "LoopHair.1", nifly::MatTransform());
	REQUIRE(skel.GetBoneRefCount("LoopHair.1") == 0);

	std::vector<std::string> newNames;
	std::string error;
	CHECK(f.project.DuplicateBoneConflicts({"LoopHair"}, {"LoopHair.1"}).front() == OutfitProject::DuplicateBoneConflict::ParentBone);
	CHECK_FALSE(f.project.DuplicateBones({"LoopHair"}, "", "", ".1", std::nullopt, newNames, error));
	CHECK(skel.GetBonePtr("LoopHair")->parent == skel.GetBonePtr("LoopHair.1"));
	CHECK(skel.GetBonePtr("LoopHair.1")->parent == nullptr);
	CHECK(f.project.NextFreeDuplicateSuffix({"LoopHair"}, "", "") == ".2");

	// A leaf left in the skeleton can be reused
	skel.AddCustomBone("LoopHair.2");
	REQUIRE(f.project.DuplicateBones({"LoopHair"}, "", "", ".2", std::nullopt, newNames, error));
	CHECK(skel.GetBonePtr("LoopHair.2")->parent == skel.GetBonePtr("LoopHair.1"));
	CHECK(skel.GetBoneRefCount("LoopHair.2") > 0);

	// A bone can't be its own copy, even when it isn't in the project
	skel.AddCustomBone("LoopLeftover");
	CHECK(f.project.DuplicateBoneConflicts({"LoopLeftover"}, {"LoopLeftover"}).front() == OutfitProject::DuplicateBoneConflict::Original);
	CHECK_FALSE(f.project.DuplicateBones({"LoopLeftover"}, "", "", "", std::nullopt, newNames, error));
}

TEST_CASE("Duplicate bone names replace text and add a suffix", "[OutfitProject][bones]") {
	CHECK(OutfitProject::DuplicateBoneName("DressBone1", "", "", ".1") == "DressBone1.1");
	CHECK(OutfitProject::DuplicateBoneName("DressBoneL1", "L", "R", "") == "DressBoneR1");
	CHECK(OutfitProject::DuplicateBoneName("aXa", "a", "bab", ".2") == "babXbab.2");
}

TEST_CASE("Mirrored bones go to the other side and the mesh stays", "[OutfitProject][bones]") {
	ProjectFixture f;
	AnimSkeleton& skel = f.skeleton;
	AddBoneChain(f.project, "MirChain", 3);

	std::unordered_map<uint16_t, float> weights{{0, 1.0f}, {5, 0.5f}};
	f.project.GetWorkAnim()->SetWeights("Body", "MirChain2", weights);

	std::map<std::string, nifly::MatTransform> before;
	for (int i = 0; i <= 3; i++)
		before[std::to_string(i)] = skel.GetBonePtr("MirChain" + std::to_string(i))->xformToGlobal;

	std::vector<UndoStateBoneXform> xforms = f.project.MirrorBonesX({"MirChain3", "MirChain1", "MirChain2"});
	REQUIRE(xforms.size() == 3);
	CHECK(xforms[0].boneName == "MirChain1");
	CHECK(xforms[2].boneName == "MirChain3");

	CHECK(skel.GetBonePtr("MirChain0")->xformToGlobal.IsNearlyEqualTo(before["0"]));
	for (int i = 1; i <= 3; i++) {
		AnimBone* bone = skel.GetBonePtr("MirChain" + std::to_string(i));
		CHECK(bone->xformToGlobal.IsNearlyEqualTo(MirrorTransformX(before[std::to_string(i)])));
		CHECK(bone->parent == skel.GetBonePtr("MirChain" + std::to_string(i - 1)));
	}
	CHECK(skel.GetBonePtr("MirChain1")->xformToGlobal.translation.x < 0.0f);

	// The skin binds follow the bones, so the mesh doesn't move
	CHECK_FALSE(f.project.GetWorkAnim()->BoneHasInconsistentTransforms("Body", "MirChain2"));

	f.project.ApplyBoneXforms(xforms, true);
	for (int i = 1; i <= 3; i++)
		CHECK(skel.GetBonePtr("MirChain" + std::to_string(i))->xformToGlobal.IsNearlyEqualTo(before[std::to_string(i)]));
	CHECK_FALSE(f.project.GetWorkAnim()->BoneHasInconsistentTransforms("Body", "MirChain2"));

	f.project.ApplyBoneXforms(xforms, false);
	CHECK(skel.GetBonePtr("MirChain3")->xformToGlobal.IsNearlyEqualTo(MirrorTransformX(before["3"])));
}

TEST_CASE("OBJ files imported into a Starfield project become Starfield geometry", "[OutfitProject]") {
	TargetGameScope targetGame{SF};
	TempFolder folder;
	AnimSkeleton skeleton;
	MeshHost host;
	OutfitProject project{skeleton, &host, false};
	host.project = &project;

	const bool withNormals = GENERATE(true, false);
	INFO("Normals in the file: " << withNormals);

	// 10 by 10 quad, 100 by 100 units after the import scale, so more than a meter across
	const auto objPath = folder.path / "Quad.obj";
	{
		std::ofstream obj(objPath);
		obj << "g Quad\n"
			<< "v 0 0 0\nv 10 0 0\nv 0 10 0\nv 10 10 0\n"
			<< "vt 0 0\nvt 1 0\nvt 0 1\nvt 1 1\n";
		if (withNormals)
			obj << "vn 0 0 1\n"
				<< "f 1/1/1 2/2/1 3/3/1\nf 2/2/1 4/4/1 3/3/1\n";
		else
			obj << "f 1/1 2/2 3/3\nf 2/2 4/4 3/3\n";
	}

	REQUIRE(project.ImportOBJ(objPath.string(), ObjImportOptions{}) == 0);
	// No warning about vertices or triangles that didn't fit
	CHECK(host.GetMessages().empty());

	NifFile* nif = project.GetWorkNif();
	REQUIRE(nif->GetHeader().GetVersion().IsSF());
	auto shape = nif->FindBlockByName<nifly::BSGeometry>("Quad");
	REQUIRE(shape);
	CHECK(shape->GetNumVertices() == 4);
	CHECK(shape->GetNumTriangles() == 2);
	// Like the game's meshes, the geometry goes to an external .mesh file
	CHECK_FALSE(shape->HasInternalGeomData());

	// The shader only names a material, there's no texture set
	auto shader = dynamic_cast<nifly::BSLightingShaderProperty*>(nif->GetShader(shape));
	REQUIRE(shader);
	CHECK(shader->TextureSetRef()->IsEmpty());

	auto checkMesh = [](const nifly::BSGeometryMeshData& data) {
		REQUIRE(data.vertices.size() == 4);
		REQUIRE(data.tris.size() == 2);
		REQUIRE(data.normals.size() == 4);
		REQUIRE(data.tangents.size() == 4);
		REQUIRE(data.tangentWs.size() == 4);
		REQUIRE(data.uvSets.size() >= 1);
		REQUIRE(data.uvSets[0].size() == 4);
		CHECK(data.vertices[3].x == Catch::Approx(100.0f).margin(0.01f));
		CHECK(data.vertices[3].y == Catch::Approx(100.0f).margin(0.01f));
		for (size_t i = 0; i < 4; i++) {
			CHECK(data.normals[i].z == Catch::Approx(1.0f).margin(0.01f));
			// The tangent follows +U, the bitangent +V. The import flips V, so V runs down: W is 0.
			CHECK(data.tangents[i].x == Catch::Approx(1.0f).margin(0.01f));
			CHECK(data.tangentWs[i] == 0);
		}
	};

	auto meshData = dynamic_cast<nifly::BSGeometryMeshData*>(shape->GetGeomData());
	REQUIRE(meshData);
	checkMesh(*meshData);
	CHECK(meshData->version == 2);
	CHECK(meshData->nWeightsPerVert == 0);
	// The positions are packed relative to the extent in whole meters
	CHECK(meshData->scale == 2.0f);

	// Written and read back with the mesh in the NIF, prepared the way saving the project does
	shape->SetInternalGeomData(true);
	project.GenerateStarfieldMeshlets(*nif);
	std::stringstream stream(std::ios::in | std::ios::out | std::ios::binary);
	REQUIRE(nif->Save(stream) == 0);
	NifFile reloaded;
	REQUIRE(reloaded.Load(stream) == 0);
	auto reloadedShape = reloaded.FindBlockByName<nifly::BSGeometry>("Quad");
	REQUIRE(reloadedShape);
	auto reloadedData = dynamic_cast<nifly::BSGeometryMeshData*>(reloadedShape->GetGeomData());
	REQUIRE(reloadedData);
	checkMesh(*reloadedData);
	CHECK(reloadedData->tris == meshData->tris);
	CHECK(reloadedData->HasMeshlets());
}

TEST_CASE("Starfield meshes grow their position scale for vertices moved past it", "[OutfitProject]") {
	NifFile nif;
	nif.Create(nifly::NiVersion::getSF());
	std::vector<Vector3> verts{{0, 0, 0}, {10, 0, 0}, {0, 10, 0}};
	std::vector<Triangle> tris{{0, 1, 2}};
	auto shape = dynamic_cast<nifly::BSGeometry*>(nif.CreateShapeFromData("Tri", &verts, &tris, nullptr));
	REQUIRE(shape);
	shape->SetInternalGeomData(true);
	auto meshData = dynamic_cast<nifly::BSGeometryMeshData*>(shape->GetGeomData());
	REQUIRE(meshData);
	REQUIRE(meshData->scale == 1.0f);

	// 300 units are more than 4 meters
	verts[1].x = 300.0f;
	nif.SetVertsForShape(shape, verts);

	std::stringstream stream(std::ios::in | std::ios::out | std::ios::binary);
	REQUIRE(nif.Save(stream) == 0);
	NifFile reloaded;
	REQUIRE(reloaded.Load(stream) == 0);
	auto reloadedData = dynamic_cast<nifly::BSGeometryMeshData*>(reloaded.FindBlockByName<nifly::BSGeometry>("Tri")->GetGeomData());
	REQUIRE(reloadedData);
	CHECK(reloadedData->scale == 5.0f);
	REQUIRE(reloadedData->vertices.size() == 3);
	CHECK(reloadedData->vertices[1].x == Catch::Approx(300.0f).margin(0.05f));
}

TEST_CASE("Duplicated Starfield shapes get their own mesh file once they differ", "[OutfitProject]") {
	TargetGameScope targetGame{SF};
	AnimSkeleton skeleton;
	MeshHost host;
	OutfitProject project{skeleton, &host, false};
	host.project = &project;

	std::vector<Vector3> verts{{0, 0, 0}, {10, 0, 0}, {0, 10, 0}};
	std::vector<Triangle> tris{{0, 1, 2}};
	auto source = project.CreateNifShapeFromData("Source", &verts, &tris, nullptr);
	REQUIRE(source);
	NifFile* nif = project.GetWorkNif();
	project.ConfigureInternalGeometry(*nif, "Outfit.nif");
	REQUIRE(nif->GetExternalGeometryPathRefs(source)[0].get() == "Outfit\\Source_0");

	auto copy = project.DuplicateShape(source, "Copy");
	REQUIRE(copy);
	auto copyPath = [&] { return nif->GetExternalGeometryPathRefs(copy)[0].get(); };
	REQUIRE(copyPath() == "Outfit\\Source_0");

	SECTION("Unchanged copies share the file") {
		project.ConfigureInternalGeometry(*nif, "Outfit.nif");
		CHECK(copyPath() == "Outfit\\Source_0");
	}
	SECTION("A changed copy gets its own file") {
		verts[2].z = 5.0f;
		nif->SetVertsForShape(copy, verts);
		project.ConfigureInternalGeometry(*nif, "Outfit.nif");
		CHECK(nif->GetExternalGeometryPathRefs(source)[0].get() == "Outfit\\Source_0");
		CHECK(copyPath() == "Outfit\\Copy_0");
	}
}

TEST_CASE("Gizmo rotation follows one model-space arc across transformed meshes", "[Gizmo]") {
	Mesh translated, rotated, mirrored;
	nifly::MatTransform first, second, third;
	first.translation = {10, 0, 0};
	second.translation = {0, 20, 0};
	second.rotation = nifly::RotVecToMat({1.5707963f, 0, 0});
	second.scale = 2;
	// A reflection reverses the sense of a rotation expressed in mesh space.
	third.translation = {0, 0, 5};
	third.rotation = nifly::Matrix3(-1, 0, 0, 0, 1, 0, 0, 0, 1);
	translated.SetXformMeshToModel(first);
	rotated.SetXformMeshToModel(second);
	mirrored.SetXformMeshToModel(third);

	TweakPickInfo start{}, end{};
	start.center = {10, 0, 0};
	start.origin = {11, 0, 0};
	start.normal = {0, 0, 1};
	end.origin = {10, 1, 0};
	SECTION("Positive quarter turn") {}
	SECTION("Negative quarter turn") {
		end.origin.y = -1;
	}

	const std::vector<Mesh*> meshes{&translated, &rotated, &mirrored};
	for (auto* mesh : meshes) {
		mesh->nVerts = 3;
		mesh->verts = std::make_unique<Vector3[]>(3);
		mesh->verts[0] = mesh->TransformPosModelToMesh(start.origin);
		mesh->verts[1] = mesh->TransformPosModelToMesh(start.center);
		mesh->verts[2] = mesh->TransformPosModelToMesh({9, 0, 0});
	}

	TB_XForm brush;
	brush.SetXFormType(1);
	UndoStateProject undo;
	undo.usss.resize(meshes.size());
	brush.strokeInit(meshes, start, undo);
	for (size_t i = 0; i < meshes.size(); ++i) {
		Mesh* mesh = meshes[i];
		brush.brushAction(mesh, end, nullptr, 0, undo.usss[i]);
		const Vector3 opposite{10, -end.origin.y, 0};
		CHECK(mesh->TransformPosMeshToModel(mesh->verts[0]).DistanceTo(end.origin) < 1e-4f);
		CHECK(mesh->TransformPosMeshToModel(mesh->verts[1]).DistanceTo(start.center) < 1e-4f);
		CHECK(mesh->TransformPosMeshToModel(mesh->verts[2]).DistanceTo(opposite) < 1e-4f);
	}
}

TEST_CASE("Gizmo scaling uses model axes and drag distance across meshes", "[Gizmo]") {
	Mesh identity, translated, rotated, scaled;
	nifly::MatTransform transform;
	transform.translation = {10, 0, 0};
	translated.SetXformMeshToModel(transform);
	transform.rotation = nifly::RotVecToMat({0, 0, 1.5707963f});
	rotated.SetXformMeshToModel(transform);
	transform.rotation = nifly::MatTransform{}.rotation;
	transform.scale = 2;
	scaled.SetXformMeshToModel(transform);

	bool uniform = false;
	SECTION("Global X") {}
	SECTION("Uniform") {
		uniform = true;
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

TEST_CASE("Gizmo strokes handle singular input", "[Gizmo]") {
	Mesh mesh;
	mesh.nVerts = 2;
	mesh.verts = std::make_unique<Vector3[]>(2);
	mesh.verts[0] = {-3, 0, 0};
	mesh.verts[1] = {3, 0, 0};
	TB_XForm brush;
	UndoStateProject undo;
	undo.usss.resize(1);
	TweakPickInfo start{}, end{};
	start.origin = {1, 0, 0};
	start.view = {1, 0, 0};
	start.normal = {0, 0, 1};
	auto update = [&]() { brush.brushAction(&mesh, end, nullptr, 0, undo.usss[0]); };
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
	SECTION("Dragging back to the start restores the exact coordinates") {
		brush.SetXFormType(2);
		brush.strokeInit({&mesh}, start, undo);
		end.origin = {4, 0, 0};
		update();
		REQUIRE(mesh.verts[1].x != Catch::Approx(3));
		brush.brushAction(&mesh, start, nullptr, 0, undo.usss[0]);
		CHECK(mesh.verts[1] == Vector3(3, 0, 0));
		CHECK(undo.usss[0].pointEndState.at(1) == Vector3(3, 0, 0));
	}
}

TEST_CASE("Gizmo rotations resolve small signed drags", "[Gizmo]") {
	Mesh mesh;
	mesh.nVerts = 1;
	mesh.verts = std::make_unique<Vector3[]>(1);
	mesh.verts[0] = {10, 0, 0};
	TB_XForm brush;
	brush.SetXFormType(1);
	TweakPickInfo start{}, drag{};
	start.origin = {1, 0, 0};
	start.normal = {0, 0, 1};
	UndoStateProject undo;
	undo.usss.resize(1);
	brush.strokeInit({&mesh}, start, undo);
	for (float dy : {-0.0001f, 0.0001f}) {
		drag.origin = {1, dy, 0};
		brush.brushAction(&mesh, drag, nullptr, 0, undo.usss.front());
		CHECK(mesh.verts[0].y == Catch::Approx(10 * dy).margin(1e-7f));
	}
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

TEST_CASE("Rest-space slider undo and redo work without a viewport mesh", "[OutfitProject][Transfer]") {
	ProjectFixture f;
	UndoStateProject step;
	const Vector3 movement(1, -2, 3);
	REQUIRE(f.ops.ChangeSliderDeltas(f.skirt, "Grow", {{0, movement}}, step).ok);
	f.host.meshes.clear();
	std::vector<Vector3> data;
	f.ops.ApplyShapeEdits(step, true);
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", data).ok);
	REQUIRE_FALSE(data.empty());
	CHECK(data.front().IsZero(true));
	f.ops.ApplyShapeEdits(step, false);
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", data).ok);
	CHECK((data.front() - movement).IsZero(true));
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

TEST_CASE("Transfer analysis and application agree without a dialog", "[OutfitProject][Transfer]") {
	SavedProjectFixture f;
	SliderTransferTarget target;
	target.shape = f.skirt;
	std::vector<Vector3> source;
	nifly::MatTransform sourceTransform, targetTransform;
	REQUIRE(f.ops.GetTransferGeometry(f.body, source, sourceTransform));
	REQUIRE(f.ops.GetTransferGeometry(f.skirt, target.points, targetTransform));
	target.toLocal = targetTransform.InverseTransform();
	target.groups.resize(target.points.size(), 0);
	SliderTransferBatch batch;
	batch.name = "Grow";
	const std::vector<Triangle> surface;
	MeshAnalysis::TransferSource geometry(source, surface, {0}, false);
	REQUIRE(f.ops.PlanSliderTransfer(f.body, geometry, sourceTransform, MeshAnalysis::TransferMode::Move, {target}, false, batch) == TransferStatus::Ready);
	REQUIRE(batch.targets.size() == 1);
	CHECK(batch.targets.front().clearedGroups.empty());
	SliderTransferBatch::Match match{};
	std::unordered_map<uint16_t, Vector3> changes;
	REQUIRE(f.ops.CalculateSliderTransfer(batch, target, false, match, &changes));
	CHECK(match.rms == Catch::Approx(batch.targets.front().rms));
	CHECK(changes.size() == target.points.size());
	std::vector<Vector3> before, after;
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, batch.name, before).ok);
	UndoStateProject undo;
	REQUIRE(f.ops.ApplySliderTransfer(batch, {target}, false, undo).ok);
	REQUIRE(undo.usss.size() == 1);
	CHECK_FALSE(f.ops.CalculateSliderTransfer(batch, target, false, match));
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, batch.name, after).ok);
	auto holds = [&](const std::vector<Vector3>& expected) {
		std::vector<Vector3> now;
		if (!f.ops.GetSliderDeltas(f.skirt, batch.name, now).ok || now.size() != expected.size())
			return false;
		for (size_t i = 0; i < now.size(); ++i)
			if (!(now[i] - expected[i]).IsZero(true))
				return false;
		return true;
	};
	f.ops.ApplyShapeEdits(undo, true);
	CHECK(holds(before));
	f.ops.ApplyShapeEdits(undo, false);
	CHECK(holds(after));
	SECTION("An identical transfer remains a no-op after saving and reopening") {
		REQUIRE(f.Save().empty());
		NonInteractiveHost host;
		OutfitProject copy{f.skeleton, &host, false};
		REQUIRE(copy.LoadFromSliderSet((f.projectFolder.path / "SliderSets" / "A.osp").u8string(), "A") == 0);
		ProjectOperations reopened(copy, f.editor);
		target.shape = copy.GetWorkNif()->FindBlockByName<NiShape>("Skirt");
		REQUIRE(target.shape);
		CHECK_FALSE(reopened.CalculateSliderTransfer(batch, target, true, match, &changes));
		CHECK(changes.empty());
	}
	SECTION("Sharing the receiver with another shape prevents the write") {
		f.project.activeSet.AddShapeTarget("Body", f.project.ShapeToTarget("Skirt"));
		CHECK_FALSE(f.ops.ValidateTransferWrites({batch}, {target}).ok);
	}
	SECTION("A converted toggle no longer accepts position edits") {
		size_t index;
		REQUIRE(f.project.SliderIndexFromName(batch.name, index));
		f.project.SetSliderToggle(index, true);
		CHECK_FALSE(f.ops.ValidateTransferWrites({batch}, {target}).ok);
	}
	SECTION("A morph changed since the analysis is not written") {
		f.ops.ApplyShapeEdits(undo, true);
		REQUIRE(f.ops.SetSliderDeltas(f.skirt, batch.name, {{0, {0, 0, 1}}}, false).ok);
		UndoStateProject again;
		CHECK_FALSE(f.ops.ApplySliderTransfer(batch, {target}, false, again).ok);
		CHECK(again.usss.empty());
	}
}

TEST_CASE("Split NIF targets share anchor coverage and undo stationary replacement", "[OutfitProject][Transfer]") {
	using namespace MeshAnalysis;
	ProjectFixture f;
	REQUIRE(f.project.ImportNIF(WriteGridNif(f.folder.path, "Right.nif", "Right", 2, 0), false) == 0);
	auto* nif = f.project.GetWorkNif();
	auto* right = nif->FindBlockByName<NiShape>("Right");
	REQUIRE(right);
	std::vector<Vector3> leftPoints, rightPoints;
	REQUIRE(nif->GetVertsForShape(f.skirt, leftPoints));
	REQUIRE(nif->GetVertsForShape(right, rightPoints));
	for (auto& v : leftPoints)
		v.x -= 12;
	nif->SetVertsForShape(f.skirt, leftPoints);
	f.host.BuildMeshes();
	std::vector<Triangle> leftTris, rightTris;
	f.skirt->GetTriangles(leftTris);
	right->GetTriangles(rightTris);
	std::vector<Vector3> pivots{{-7, 5, 0}, {5, 5, 0}};
	std::vector<size_t> counts(2), leftGroups, rightGroups;
	REQUIRE(AssignTransferParts(leftPoints, leftTris, pivots, leftGroups, &counts));
	CHECK(counts[1] == 0);
	REQUIRE(AssignTransferParts(rightPoints, rightTris, pivots, rightGroups, &counts));
	CHECK(counts[0] == leftPoints.size());
	CHECK(counts[1] == rightPoints.size());
	std::vector<RigidMotion> motions;
	REQUIRE(FitTransfer(pivots, {}, {{0, 1, 0}, {}}, {0, 1}, TransferMode::Move, false, motions));
	REQUIRE(f.ops.SetSliderDeltas(right, "Grow", {{0, {0, 0, 2}}}, false).ok);
	std::vector<Vector3> leftOld, rightOld;
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", leftOld).ok);
	REQUIRE(f.ops.GetSliderDeltas(right, "Grow", rightOld).ok);
	std::unordered_map<uint16_t, Vector3> changes;
	double rms;
	std::vector<size_t> clearedGroups;
	UndoStateProject step;
	REQUIRE(TransferChanges(leftPoints, leftGroups, motions, {}, leftOld, false, rms, clearedGroups, &changes));
	CHECK(clearedGroups.empty());
	REQUIRE(f.ops.ChangeSliderDeltas(f.skirt, "Grow", changes, step).ok);
	CHECK_FALSE(TransferChanges(rightPoints, rightGroups, motions, {}, rightOld, false, rms, clearedGroups, &changes));
	CHECK(changes.empty());
	REQUIRE(TransferChanges(rightPoints, rightGroups, motions, {}, rightOld, true, rms, clearedGroups, &changes));
	CHECK(clearedGroups == std::vector<size_t>{1});
	REQUIRE(f.ops.ChangeSliderDeltas(right, "Grow", changes, step).ok);
	REQUIRE(step.usss.size() == 2);
	auto verify = [&](bool applied) {
		std::vector<Vector3> leftNow, rightNow;
		REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", leftNow).ok);
		REQUIRE(f.ops.GetSliderDeltas(right, "Grow", rightNow).ok);
		for (size_t i = 0; i < leftNow.size(); i++)
			CHECK((leftNow[i] - (applied ? Vector3(0, 1, 0) : leftOld[i])).IsZero(true));
		for (size_t i = 0; i < rightNow.size(); i++)
			CHECK((rightNow[i] - (applied ? Vector3() : rightOld[i])).IsZero(true));
		if (applied)
			CHECK_FALSE(TransferChanges(rightPoints, rightGroups, motions, {}, rightNow, true, rms, clearedGroups));
	};
	verify(true);
	f.ops.ApplyShapeEdits(step, true);
	verify(false);
	f.ops.ApplyShapeEdits(step, false);
	verify(true);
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

TEST_CASE("Slider transfer rejects colliding storage before the first write", "[OutfitProject][Transfer]") {
	ProjectFixture f;
	f.project.AddEmptySlider("2Grow");
	REQUIRE(f.project.ImportNIF(WriteGridNif(f.folder.path, "Skirt2.nif", "Skirt2", 2, 0), false) == 0);
	SliderTransferTarget left, right;
	left.shape = f.skirt;
	right.shape = f.project.GetWorkNif()->FindBlockByName<NiShape>("Skirt2");
	REQUIRE(right.shape);
	SliderTransferBatch a, b;
	a.name = "2Grow";
	a.targets.push_back({0, 0, {}});
	b.name = "Grow";
	b.targets.push_back({1, 0, {}});
	REQUIRE(f.ops.ValidateTransferWrites({a}, {left, right}).ok);
	REQUIRE(f.ops.ValidateTransferWrites({b}, {left, right}).ok);
	CHECK_FALSE(f.ops.ValidateTransferWrites({a, b}, {left, right}).ok);
	REQUIRE(f.ops.SetSliderDeltas(left.shape, a.name, {{0, {0, 1, 0}}}, false).ok);
	CHECK_FALSE(f.ops.ValidateTransferWrites({b}, {left, right}).ok);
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

TEST_CASE("Slider Transfer writes one undo step per slider across 10 receivers and 41 sliders", "[OutfitProject][Transfer]") {
	ProjectFixture f;
	std::vector<SliderTransferTarget> targets(10);
	for (int k = 0; k < 10; ++k) {
		const auto name = "Receive" + std::to_string(k);
		REQUIRE(f.project.ImportNIF(WriteGridNif(f.folder.path, name + ".nif", name, 140, 0.2f + k), false) == 0);
		auto& target = targets[k];
		target.shape = f.project.GetWorkNif()->FindBlockByName<NiShape>(name);
		nifly::MatTransform transform;
		REQUIRE(f.ops.GetTransferGeometry(target.shape, target.points, transform));
		target.toLocal = transform.InverseTransform();
		target.groups.resize(target.points.size());
	}

	std::vector<SliderTransferBatch> plan(41);
	for (int i = 0; i < 41; ++i) {
		auto& batch = plan[i];
		batch.name = "Lift" + std::to_string(i);
		f.project.AddEmptySlider(batch.name);
		batch.motions.resize(1);
		batch.motions[0].movement = {0, 2, 0};
		for (int j = 0; j < 10; ++j) {
			SliderTransferBatch::Match match{};
			match.index = j;
			REQUIRE(f.ops.CalculateSliderTransfer(batch, targets[j], false, match));
			batch.targets.push_back(match);
		}
	}
	REQUIRE(f.ops.ValidateTransferWrites(plan, targets).ok);

	UndoHistory history;
	for (auto& batch : plan) {
		auto undo = std::make_unique<UndoStateProject>();
		REQUIRE(f.ops.ApplySliderTransfer(batch, targets, false, *undo).ok);
		CHECK(undo->usss.size() == targets.size());
		history.PushState(std::move(undo));
	}

	auto moved = [&](size_t slider, size_t target) {
		std::vector<Vector3> data;
		return f.ops.GetSliderDeltas(targets[target].shape, plan[slider].name, data).ok && !data.empty() && !data[0].IsZero(true);
	};
	for (bool undo : {true, false}) {
		int count = 0;
		while (undo ? history.CanUndo() : history.CanRedo()) {
			auto* state = undo ? history.GetCurState() : history.GetNextState();
			REQUIRE(state);
			f.ops.ApplyShapeEdits(*state, undo);
			if (undo)
				history.BackStepHistory();
			else
				history.ForwardStepHistory();
			++count;
		}
		CHECK(count == 40);
		// The first slider fell out of the 40 step history and stays.
		for (size_t j = 0; j < targets.size(); ++j) {
			CAPTURE(undo, j);
			CHECK(moved(0, j));
			CHECK(moved(1, j) == !undo);
			CHECK(moved(40, j) == !undo);
		}
	}
}
