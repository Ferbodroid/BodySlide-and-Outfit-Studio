/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#pragma once

#include "components/SliderSetIndex.h"
#include "project/ProjectOperations.h"
#include "utils/ConfigurationManager.h"

#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <map>
#include <memory>
#include <random>
#include <set>

namespace ProjectTest {
using nifly::NifFile;
using nifly::NiShape;
using nifly::Triangle;
using nifly::Vector2;
using nifly::Vector3;

// Flat grid in the XY plane at height z, (n + 1) x (n + 1) vertices spanning 0 to size
inline void MakeGrid(int n, float size, float z, std::vector<Vector3>& verts, std::vector<Triangle>& tris, std::vector<Vector2>& uvs) {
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

inline std::string WriteGridNif(const std::filesystem::path& dir, const std::string& fileName, const std::string& shapeName, int n, float z) {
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
} // namespace ProjectTest
