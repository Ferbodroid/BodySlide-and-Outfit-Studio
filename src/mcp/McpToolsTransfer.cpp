/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#include "OutfitStudioMcp.h"
#include "McpSnapshots.h"
#include "McpHelpers.h"
#include "components/MeshAnalysis.h"
#include "project/ProjectOperations.h"
#include "project/StudioSession.h"

#include "components/TransferPreset.h"
#include <cctype>
#include <filesystem>
#include <fstream>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <limits>
#include <set>
#include <sstream>
#include <utility>

using nlohmann::json;
using namespace nifly;

namespace {

class TransferFingerprint {
	std::uint64_t value = 14695981039346656037ull;

	void AddBytes(const void* data, size_t size) {
		const auto* bytes = static_cast<const unsigned char*>(data);
		for (size_t i = 0; i < size; ++i) {
			value ^= bytes[i];
			value *= 1099511628211ull;
		}
	}

public:
	void AddUInt64(std::uint64_t v) { AddBytes(&v, sizeof(v)); }
	void AddBool(bool v) { AddUInt64(v ? 1 : 0); }
	void AddString(const std::string& v) {
		AddUInt64(v.size());
		AddBytes(v.data(), v.size());
	}
	void AddFloat(float v) {
		std::uint32_t bits = 0;
		std::memcpy(&bits, &v, sizeof(bits));
		AddBytes(&bits, sizeof(bits));
	}
	void AddVector(const Vector3& v) {
		AddFloat(v.x);
		AddFloat(v.y);
		AddFloat(v.z);
	}
	void AddVectors(const std::vector<Vector3>& values) {
		AddUInt64(values.size());
		for (const auto& v : values)
			AddVector(v);
	}
	void AddTransform(const MatTransform& transform) {
		AddVector(transform.ApplyTransformToDiff(Vector3(1.0f, 0.0f, 0.0f)));
		AddVector(transform.ApplyTransformToDiff(Vector3(0.0f, 1.0f, 0.0f)));
		AddVector(transform.ApplyTransformToDiff(Vector3(0.0f, 0.0f, 1.0f)));
	}
	std::string ToString() const {
		std::ostringstream out;
		out << std::hex << std::setfill('0') << std::setw(16) << value;
		return out.str();
	}
};

struct TransferPlan {
	NiShape* source = nullptr;
	std::string sourceName;
	std::vector<SliderTransferTarget> targets;
	std::vector<SliderTransferBatch> batches;
	std::vector<std::string> sliders;
	bool replace = false;
	std::string fingerprint;
	json report;
	size_t changedTargets = 0;
	size_t clearing = 0;
	size_t external = 0;
	size_t skipped = 0;
	bool requiresRiskConfirmation = false;
};

json TransferInputSchema(bool apply) {
	json properties = {
		{"source", McpProp("string", "Source shape: the reference or a master outfit shape")},
		{"targets", McpStringList("Receiving outfit shapes. Must not include the source or reference shape.")},
		{"sliders", McpStringList("Position sliders to transfer; zap, UV, clamp and toggle sliders are not supported")},
		{"anchors", McpIntList("One or two source vertex indices. If omitted, uses the committed viewport anchors on source, unless autoAnchors is given.")},
		{"autoAnchors", {{"type", "string"}, {"enum", {"one", "pair"}}, {"description", "Automatically find one source anchor or a left/right pair from the combined target geometry. Cannot be combined with anchors."}}},
		{"mode", {{"type", "string"}, {"enum", {"move", "anchored", "centroid"}}, {"description", "Reference source: move, rotate around the anchor, or rotate around the patch centroid. A master source uses centroid rotation for either rotation mode."}}},
		{"allowScale", McpProp("boolean", "Allow uniform scale as well as movement/rotation. Default false.")},
		{"replace", McpProp("boolean", "Replace existing target morphs instead of protecting them. Default false.")}
	};
	std::vector<std::string> required = {"source", "targets", "sliders"};
	if (apply) {
		properties["planFingerprint"] = McpProp("string", "Fingerprint returned by analyze_slider_transfer for the exact plan being approved");
		properties["confirm"] = McpProp("boolean", "Must be true to write the analyzed transfer");
		properties["confirmRisks"] = McpProp("boolean", "Must be true if the analysis reports fit warnings, replacement, cleared movement, linked data localization or more than 40 undo steps");
		required.push_back("planFingerprint");
		required.push_back("confirm");
	}
	for (const char* list : {"targets", "sliders", "anchors"}) {
		properties[list]["minItems"] = 1;
		properties[list]["uniqueItems"] = true;
	}
	properties["anchors"]["maxItems"] = 2;
	properties["anchors"]["items"]["minimum"] = 0;
	json schema = McpSchema(properties, required);
	schema["additionalProperties"] = false;
	schema["not"] = {{"required", {"anchors", "autoAnchors"}}};
	return schema;
}

std::vector<int> ResolveTransferAnchors(IStudioSession& session, const json& args, const std::string& sourceName,
                                        const std::vector<Vector3>& body, const std::vector<Vector3>& allTargetPoints) {
	std::vector<int> anchors;
	const bool hasAnchors = McpArgs::Has(args, "anchors");
	const bool hasAutoAnchors = McpArgs::Has(args, "autoAnchors");
	if (hasAnchors && hasAutoAnchors)
		throw McpToolError("Use anchors or autoAnchors, not both.");
	if (hasAnchors) {
		if (!args["anchors"].is_array())
			McpArgs::Wrong("anchors", "an array of vertex indices");
		for (const auto& item : args["anchors"])
			anchors.push_back(McpArgs::Index(item, "anchors"));
	}
	else if (hasAutoAnchors) {
		const std::string automatic = McpArgs::String(args, "autoAnchors");
		if (automatic != "one" && automatic != "pair")
			throw McpToolError("autoAnchors must be 'one' or 'pair'.");
		anchors = MeshAnalysis::DetectTransferAnchors(body, allTargetPoints, automatic == "pair");
		if (anchors.empty()) {
			if (automatic == "pair")
				throw McpToolError("Could not detect a left/right anchor pair across X = 0. Try autoAnchors='one' or pass explicit anchors.");
			throw McpToolError("Could not detect a source anchor from the target geometry. Pass an explicit anchors value.");
		}
	}
	else {
		const PivotAnchorState state = session.GetPivotAnchorState();
		if (state.captureActive)
			throw McpToolError("Finish or cancel viewport anchor picking before analyzing a transfer.");
		if (state.anchors.empty())
			throw McpToolError("Give anchors or set one or two committed viewport anchors on the source shape.");
		for (const auto& anchor : state.anchors) {
			if (anchor.shapeName != sourceName)
				throw McpToolError("All committed viewport anchors must belong to the selected source shape. Pass anchors explicitly or reset the viewport anchors.");
			anchors.push_back(anchor.vertexIndex);
		}
	}

	if (anchors.empty() || anchors.size() > 2)
		throw McpToolError("Slider Transfer needs exactly one or two source anchors.");
	return anchors;
}

void FingerprintReceiversAndSliders(TransferFingerprint& fingerprint, OutfitProject& project,
                                    ProjectOperations& ops, const TransferPlan& plan) {
	fingerprint.AddUInt64(plan.targets.size());
	for (const auto& target : plan.targets) {
		const std::string name = target.shape->name.get();
		fingerprint.AddString(name);
		const auto folders = project.activeSet.GetShapeDataFolders(name);
		fingerprint.AddUInt64(folders.size());
		for (const auto& folder : folders)
			fingerprint.AddString(folder);
		fingerprint.AddUInt64(target.points.size());
		std::vector<Triangle> triangles;
		target.shape->GetTriangles(triangles);
		fingerprint.AddUInt64(MeshAnalysis::TransferTopology(target.points.size(), triangles));
		fingerprint.AddVectors(target.points);
		fingerprint.AddTransform(target.toLocal);
	}
	fingerprint.AddUInt64(plan.sliders.size());
	for (const auto& name : plan.sliders) {
		size_t index = 0;
		project.SliderIndexFromName(name, index);
		fingerprint.AddString(name);
		fingerprint.AddUInt64(index);
		std::vector<Vector3> deltas;
		auto hashMorph = [&](NiShape* shape) {
			if (!ops.GetSliderDeltas(shape, name, deltas).ok)
				throw McpToolError("Could not fingerprint morph for slider '" + name + "'.");
			fingerprint.AddVectors(deltas);
		};
		hashMorph(plan.source);
		for (const auto& target : plan.targets) {
			hashMorph(target.shape);
			fingerprint.AddBool(project.SliderDataIsExternal(name, target.shape));
			// Slider aliases are keyed by morph target, which can differ from the shape.
			// A relink can change what will be localized without changing any deltas.
			const std::string& shapeName = target.shape->name.get();
			auto key = project.activeSet.ShapeToTarget(shapeName);
			if (key.empty())
				key = shapeName;
			fingerprint.AddString(key);
			auto& slider = project.activeSet[index];
			const auto alias = slider.TargetDataName(key);
			fingerprint.AddString(alias);
			if (auto* file = slider.GetDataFile(alias)) {
				fingerprint.AddString(file->fileName);
				fingerprint.AddBool(file->bLocal);
				fingerprint.AddBool(file->bInherited);
			}
		}
	}
}

enum class TransferPurpose { Analyze, Verify, Preset };

TransferPlan BuildTransferPlan(OutfitStudioMcp& mcp, const json& args, TransferPurpose purpose = TransferPurpose::Analyze) {
	const bool presetOnly = purpose == TransferPurpose::Preset;
	OutfitProject& project = mcp.Project();
	IStudioSession& session = mcp.Session();
	ProjectOperations ops = mcp.Ops();

	TransferPlan plan;
	plan.sourceName = McpArgs::String(args, "source");
	plan.source = mcp.Shape(plan.sourceName);
	NiShape* reference = project.GetBaseShape();
	for (const char* list : {"targets", "sliders"})
		if (args.contains(list) && !args[list].is_array())
			McpArgs::Wrong(list, "an array of strings");
	const std::vector<std::string> targetNames = McpArgs::Strings(args, "targets");
	plan.sliders = McpArgs::Strings(args, "sliders");
	plan.replace = McpArgs::Bool(args, "replace", false);
	const bool allowScale = McpArgs::Bool(args, "allowScale", false);
	const std::string modeName = McpArgs::String(args, "mode", "move");

	if (targetNames.empty() && (!presetOnly || McpArgs::Has(args, "autoAnchors")))
		throw McpToolError("Name at least one receiving shape in targets.");
	if (!presetOnly && plan.sliders.empty())
		throw McpToolError("Choose at least one position slider in sliders.");

	std::set<std::string> uniqueTargets;
	std::vector<Vector3> allTargetPoints;
	for (const auto& name : targetNames) {
		if (!uniqueTargets.insert(name).second)
			throw McpToolError("Target '" + name + "' is listed more than once.");
		NiShape* shape = mcp.Shape(name);
		if (shape == plan.source)
			throw McpToolError("The source shape can't also be a receiving target.");
		if (project.IsBaseShape(shape))
			throw McpToolError("The reference shape can't receive a slider transfer.");
		if (presetOnly && !McpArgs::Has(args, "autoAnchors"))
			continue;
		SliderTransferTarget target;
		target.shape = shape;
		MatTransform targetToGlobal;
		if (!ops.GetTransferGeometry(shape, target.points, targetToGlobal) || target.points.empty())
			throw McpToolError("Could not read transfer geometry for target '" + name + "'.");
		target.toLocal = targetToGlobal.InverseTransform();
		if (McpArgs::Has(args, "autoAnchors"))
			allTargetPoints.insert(allTargetPoints.end(), target.points.begin(), target.points.end());
		plan.targets.push_back(std::move(target));
	}

	std::vector<Vector3> body;
	MatTransform toGlobal;
	if (!ops.GetTransferGeometry(plan.source, body, toGlobal) || body.empty())
		throw McpToolError("Could not read transfer geometry for source '" + plan.sourceName + "'.");
	std::vector<Triangle> surface;
	plan.source->GetTriangles(surface);
	if (surface.empty())
		throw McpToolError("The source shape has no surface triangles.");

	const auto anchors = ResolveTransferAnchors(session, args, plan.sourceName, body, allTargetPoints);
	std::set<int> uniqueAnchors;
	std::vector<Vector3> pivots;
	for (int vertex : anchors) {
		if (vertex < 0 || static_cast<size_t>(vertex) >= body.size())
			throw McpToolError("Source anchor vertex " + std::to_string(vertex) + " doesn't exist.");
		if (!uniqueAnchors.insert(vertex).second)
			throw McpToolError("Source anchor vertices must be distinct.");
		pivots.push_back(body[vertex]);
	}
	if (pivots.size() == 2 && (pivots[0] - pivots[1]).IsZero())
		throw McpToolError("The two source anchors occupy the same position. Choose distinct vertices or use one anchor.");

	MeshAnalysis::TransferMode requestedMode;
	if (modeName == "move")
		requestedMode = MeshAnalysis::TransferMode::Move;
	else if (modeName == "anchored")
		requestedMode = MeshAnalysis::TransferMode::Anchored;
	else if (modeName == "centroid")
		requestedMode = MeshAnalysis::TransferMode::Centroid;
	else
		throw McpToolError("mode must be 'move', 'anchored' or 'centroid'.");
	if (allowScale && requestedMode == MeshAnalysis::TransferMode::Move)
		throw McpToolError("Uniform scaling is available only with a rotation mode.");
	const auto fitMode = plan.source == reference || requestedMode == MeshAnalysis::TransferMode::Move
		? requestedMode : MeshAnalysis::TransferMode::Centroid;

	std::set<std::string> uniqueSliders;
	for (const auto& name : plan.sliders) {
		if (!uniqueSliders.insert(name).second)
			throw McpToolError("Slider '" + name + "' is listed more than once.");
		size_t index = 0;
		if (!project.SliderIndexFromName(name, index))
			throw McpToolError("There is no slider '" + name + "'. list_sliders lists them.");
		if (project.SliderZap(index) || project.SliderUV(index) || project.SliderClamp(index) || project.SliderToggle(index))
			throw McpToolError("'" + name + "' isn't a position slider and can't be transferred.");
	}

	if (presetOnly) {
		MeshAnalysis::TransferPreset preset;
		preset.source = plan.sourceName;
		preset.reference = plan.source == reference;
		preset.mode = preset.reference ? static_cast<int>(fitMode) : (fitMode == MeshAnalysis::TransferMode::Move ? 0 : 1);
		preset.replace = plan.replace;
		preset.allowScale = allowScale;
		preset.sliders = std::move(uniqueSliders);
		preset.anchors = "ST1 " + std::to_string(MeshAnalysis::TransferTopology(body.size(), surface));
		for (int vertex : anchors)
			preset.anchors += " " + std::to_string(vertex);
		plan.report = {{"anchors", anchors}, {"preset", preset.Encode()}};
		return plan;
	}

	// The fingerprint covers the project instance, rest geometry/topology, transforms, slider morphs,
	// target data ownership and all transfer options. Apply recomputes it before writing anything.
	TransferFingerprint fingerprint;
	fingerprint.AddUInt64(project.GetInstanceId());
	fingerprint.AddString(plan.sourceName);
	fingerprint.AddBool(plan.source == reference);
	fingerprint.AddUInt64(static_cast<std::uint64_t>(fitMode));
	fingerprint.AddUInt64(body.size());
	fingerprint.AddUInt64(MeshAnalysis::TransferTopology(body.size(), surface));
	fingerprint.AddVectors(body);
	fingerprint.AddTransform(toGlobal);
	fingerprint.AddUInt64(anchors.size());
	for (int vertex : anchors)
		fingerprint.AddUInt64(static_cast<std::uint64_t>(vertex));
	fingerprint.AddString(McpArgs::String(args, "autoAnchors", McpArgs::Has(args, "anchors") ? "explicit" : "viewport"));
	fingerprint.AddString(modeName);
	fingerprint.AddBool(allowScale);
	fingerprint.AddBool(plan.replace);
	FingerprintReceiversAndSliders(fingerprint, project, ops, plan);
	plan.fingerprint = fingerprint.ToString();
	if (purpose == TransferPurpose::Verify)
		return plan;

	std::vector<size_t> coverage(pivots.size());
	for (auto& target : plan.targets) {
		std::vector<Triangle> triangles;
		target.shape->GetTriangles(triangles);
		if (!MeshAnalysis::AssignTransferParts(target.points, triangles, pivots, target.groups, &coverage))
			throw McpToolError("Invalid target or anchor geometry on '" + target.shape->name.get() + "'.");
	}
	if (std::find(coverage.begin(), coverage.end(), 0) != coverage.end())
		throw McpToolError("Each anchor needs at least one receiving piece across the target selection. Select both sides or use one anchor.");

	MeshAnalysis::TransferSource geometry(body, surface, anchors, plan.source != reference, allowScale);
	std::vector<std::string> stationary;
	std::vector<std::string> fitFailures;
	std::vector<std::string> noWritableTargets;
	json warnings = json::array();
	json sliderReports = json::array();
	json skippedTargets = json::array();

	for (const auto& name : plan.sliders) {
		SliderTransferBatch batch;
		batch.name = name;
		std::vector<TransferSkip> skipped;
		const auto status = ops.PlanSliderTransfer(plan.source, geometry, toGlobal, fitMode, plan.targets, plan.replace, batch, &skipped);
		if (status == TransferStatus::ReadError)
			throw McpToolError("Could not read source morph for slider '" + name + "'.");
		if (status == TransferStatus::Stationary) {
			stationary.push_back(name);
			continue;
		}
		if (status == TransferStatus::FitError) {
			fitFailures.push_back(name);
			continue;
		}

		for (const auto& skip : skipped) {
			json item = {{"slider", name}, {"shape", plan.targets.at(skip.index).shape->name.get()}};
			switch (skip.reason) {
			case TransferSkip::Reason::Linked: item["reason"] = "linked_morph_protected"; break;
			case TransferSkip::Reason::Existing: item["reason"] = "existing_morph_protected"; break;
			case TransferSkip::Reason::Unavailable:
				item["reason"] = "target_morph_unavailable";
				item["detail"] = skip.detail;
				break;
			case TransferSkip::Reason::NoChange: item["reason"] = "no_writable_change"; break;
			}
			skippedTargets.push_back(std::move(item));
		}
		if (batch.targets.empty()) {
			noWritableTargets.push_back(name);
			continue;
		}

		json motions = json::array();
		double worstRatio = 0.0;
		for (size_t i = 0; i < batch.motions.size(); ++i) {
			const auto& motion = batch.motions[i];
			motions.push_back({
				{"anchor", anchors[i]},
				{"samples", motion.fit.samples},
				{"rms", motion.fit.rms},
				{"maximum", motion.fit.maximum},
				{"motionRms", motion.fit.motionRms},
				{"uniformScale", motion.turn.scale}
			});
			if (motion.fit.NeedsReview()) {
				const double ratio = motion.fit.motionRms > 0.0 ? motion.fit.rms / motion.fit.motionRms
					: std::numeric_limits<double>::infinity();
				worstRatio = std::max(worstRatio, ratio);
			}
		}
		json matches = json::array();
		for (const auto& match : batch.targets) {
			const auto& target = plan.targets.at(match.index);
			json cleared = json::array();
			for (size_t group : match.clearedGroups)
				cleared.push_back(group < anchors.size() ? anchors[group] : -1);
			matches.push_back({
				{"shape", target.shape->name.get()},
				{"rmsChange", match.rms},
				{"clearedAnchorGroups", cleared}
			});
			plan.clearing += match.clearedGroups.size();
			plan.changedTargets++;
			if (project.SliderDataIsExternal(name, target.shape))
				plan.external++;
		}
		if (batch.needsReview)
			warnings.push_back({
				{"slider", name},
				{"worstRelativeRms", std::isfinite(worstRatio) ? json(worstRatio) : json("infinite")}
			});
		sliderReports.push_back({
			{"slider", name},
			{"needsReview", batch.needsReview},
			{"fits", motions},
			{"targets", matches}
		});
		plan.batches.push_back(std::move(batch));
	}

	if (!plan.batches.empty()) {
		const auto validation = ops.ValidateTransferWrites(plan.batches, plan.targets);
		if (!validation.ok)
			throw McpToolError(validation.error);
	}
	plan.skipped = plan.sliders.size() * plan.targets.size() - plan.changedTargets;

	std::vector<std::string> riskReasons;
	if (!warnings.empty())
		riskReasons.push_back("high fitting error");
	if (plan.clearing)
		riskReasons.push_back("existing movement will be cleared in stationary anchor groups");
	if (plan.external)
		riskReasons.push_back("linked slider data will become local copies");
	if (plan.batches.size() > 40)
		riskReasons.push_back("only the last 40 slider changes can be undone");
	if (plan.replace)
		riskReasons.push_back("replace existing target morphs is enabled");
	plan.requiresRiskConfirmation = !riskReasons.empty();


	json targetList = json::array();
	for (const auto& target : plan.targets)
		targetList.push_back(target.shape->name.get());
	plan.report = {
		{"source", plan.sourceName},
		{"targets", targetList},
		{"anchors", anchors},
		{"mode", modeName},
		{"effectiveMode", fitMode == MeshAnalysis::TransferMode::Move ? "move"
			: fitMode == MeshAnalysis::TransferMode::Anchored ? "anchored" : "centroid"},
		{"allowScale", allowScale},
		{"replace", plan.replace},
		{"requestedSliders", plan.sliders.size()},
		{"plannedSliders", plan.batches.size()},
		{"targetChanges", plan.changedTargets},
		{"skippedTargetChanges", plan.skipped},
		{"clearedAnchorGroups", plan.clearing},
		{"linkedMorphsToLocalize", plan.external},
		{"stationarySliders", stationary},
		{"fitFailures", fitFailures},
		{"noWritableTargets", noWritableTargets},
		{"skippedTargets", skippedTargets},
		{"warnings", warnings},
		{"sliders", sliderReports},
		{"requiresRiskConfirmation", plan.requiresRiskConfirmation},
		{"riskReasons", riskReasons},
		{"planFingerprint", plan.fingerprint}
	};
	return plan;
}

struct TransferStatusReport : SliderTransferResult {
	McpToolResult Result(const TransferPlan& plan) const {
		McpToolResult result;
		result.data = {
			{"planFingerprint", plan.fingerprint},
			{"appliedSliders", appliedSliders},
			{"appliedTargets", appliedTargets},
			{"localizedTargets", localizedTargets},
			{"changed", projectChanged},
			{"completed", failure.empty()},
			{"partial", !failure.empty() && projectChanged}
		};
		if (!failure.empty()) {
			result.isError = true;
			result.data["error"] = failure;
			result.data["failure"] = failure;
		}
		return result;
	}
};

std::string PresetPath(const json& args) {
	const auto path = McpFilePath(McpArgs::String(args, "path"));
	auto ext = std::filesystem::u8path(path).extension().string();
	std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	if (path.find('\0') != std::string::npos || ext != ".stanchors")
		throw McpToolError("Use a .stanchors preset path.");
	return path;
}

void AddTransferPresetTools(OutfitStudioMcp& mcp) {
	McpTool save;
	save.name = "save_slider_transfer_preset";
	save.destructive = true;
	save.description = "Save a Slider Transfer analysis setup in the GUI's .stanchors format. "
		"Automatic or viewport anchors are resolved to source vertices. Targets are required only for automatic detection. No approval is saved.";
	save.inputSchema = TransferInputSchema(false);
	save.inputSchema["properties"]["path"] = McpProp("string", "Destination .stanchors file.");
	save.inputSchema["properties"]["overwrite"] = McpProp("boolean", "Allow replacing an existing preset.");
	save.inputSchema["required"] = json::array({"source", "path"});
	save.handler = [&mcp, fields = save.inputSchema["properties"]](const json& args) {
		McpArgs::CheckFields(args, fields);
		const auto path = PresetPath(args);
		McpCheckOverwrite(path, args);
		const auto plan = BuildTransferPlan(mcp, args, TransferPurpose::Preset);
		if (!MeshAnalysis::TransferPreset::Save(std::filesystem::u8path(path), plan.report.at("preset").get_ref<const std::string&>()))
			throw McpToolError("Could not save the transfer preset.");
		McpToolResult result;
		result.data = {{"path", path}, {"anchors", plan.report.at("anchors")}};
		return result;
	};
	mcp.AddTool(std::move(save));

	McpTool load;
	load.name = "load_slider_transfer_preset";
	load.readOnly = true;
	load.description = "Load a GUI .stanchors preset. Give targets for optional analysis. "
		"Returns settings and unavailable sliders. ST1 needs source. No edits or approval.";
	load.inputSchema = McpSchema({
		{"path", McpProp("string", "Existing .stanchors file.")},
		{"targets", McpStringList("Receiving shapes.")},
		{"source", McpProp("string", "Source for legacy ST1 files.")},
		{"sliders", McpStringList("Position sliders for legacy ST1 or empty slider lists.")}
	}, {"path"});
	load.handler = [&mcp, fields = load.inputSchema["properties"]](const json& args) {
		McpArgs::CheckFields(args, fields);
		const auto path = std::filesystem::u8path(PresetPath(args));
		if (!std::filesystem::is_regular_file(path))
			throw McpToolError("Expected a regular preset file.");
		const auto size = std::filesystem::file_size(path);
		if (!size || size > 1024 * 1024)
			throw McpToolError("Expected a nonempty preset up to 1 MiB.");
		std::ifstream in(path, std::ios::binary);
		std::string data(static_cast<size_t>(size), '\0');
		if (!in.read(data.data(), static_cast<std::streamsize>(size)) || in.peek() != std::char_traits<char>::eof() || in.bad())
			throw McpToolError("Could not read the complete preset.");
		auto preset = MeshAnalysis::TransferPreset::Decode(data);
		if (!preset)
			throw McpToolError("Invalid transfer preset.");
		const bool legacy = preset->source.empty();
		const auto source = legacy ? McpArgs::String(args, "source") : preset->source;
		auto* shape = mcp.Shape(source);
		if (!legacy && (preset->reference != (shape == mcp.Project().GetBaseShape()) || McpArgs::Has(args, "source")))
			throw McpToolError("ST2 requires the saved source and reference role. Omit source.");
		const auto anchors = MeshAnalysis::ReadAnchorPreset(preset->anchors, shape->GetNumVertices(), ShapeTriangles(shape));
		if (anchors.empty())
			throw McpToolError("Preset anchors do not match the source topology.");
		if (!preset->sliders.empty() && McpArgs::Has(args, "sliders"))
			throw McpToolError("This preset already specifies its sliders.");
		auto& project = mcp.Project();
		std::vector<std::string> sliders = McpArgs::Strings(args, "sliders"), unavailable;
		for (const auto& name : preset->sliders) {
			size_t index = 0;
			if (!project.SliderIndexFromName(name, index) || project.SliderZap(index) || project.SliderUV(index)
			    || project.SliderClamp(index) || project.SliderToggle(index))
				unavailable.push_back(name);
			else
				sliders.push_back(name);
		}
		json input = {{"source", source}, {"anchors", anchors}, {"sliders", sliders},
			{"mode", preset->mode == 0 ? "move" : preset->mode == 2 || !preset->reference ? "centroid" : "anchored"},
			{"replace", preset->replace}, {"allowScale", preset->allowScale}};
		McpToolResult result;
		if (args.contains("targets"))
			input["targets"] = args.at("targets");
		result.data = {{"arguments", input}, {"unavailableSliders", unavailable}, {"analysis", nullptr}};
		if (input.contains("targets") && !sliders.empty())
			result.data["analysis"] = BuildTransferPlan(mcp, input).report;
		return result;
	};
	mcp.AddTool(std::move(load));
}

} // namespace

void AddTransferTools(OutfitStudioMcp& mcp) {
	AddTransferPresetTools(mcp);
	McpTool analyze;
	analyze.name = "analyze_slider_transfer";
	analyze.description =
		"Plans the same whole-piece Slider Transfer as the dialog, without changing project data. "
		"Give a reference or master source, explicit receiving shapes and position sliders. Anchors can be "
		"source vertex indices, auto-detected as one or a left/right pair, or omitted to use the committed "
		"viewport anchors on the source. Returns fit errors, target changes, replacement/clearing risks and "
		"a planFingerprint. Pass that fingerprint to apply_slider_transfer; any relevant project change invalidates it.";
	analyze.inputSchema = TransferInputSchema(false);
	analyze.readOnly = true;
	analyze.handler = [&mcp, properties = analyze.inputSchema["properties"]](const json& args) {
		McpArgs::CheckFields(args, properties);
		TransferPlan plan = BuildTransferPlan(mcp, args);
		McpToolResult result;
		result.data = plan.report;
		return result;
	};
	mcp.AddTool(std::move(analyze));

	McpTool apply;
	apply.name = "apply_slider_transfer";
	apply.description =
		"Applies the exact plan returned by analyze_slider_transfer. Repeat the same source, targets, sliders, "
		"anchors or autoAnchors, mode, allowScale and replace arguments, and pass its planFingerprint. Rebuilds "
		"the plan and refuses if its fingerprint changed. Requires confirm=true and, when the analysis reports any risk reason, "
		"confirmRisks=true. Refuses during anchor editing or physics preview. Each changed slider is one undo step. "
		"Undo does not restore links. A mandatory in-memory snapshot is saved before writing, even for undoable changes. "
		"Use snapshot_restore with autoSnapshot to recover links and deltas. Restoring clears undo history and viewport anchors.";
	apply.inputSchema = TransferInputSchema(true);
	apply.handler = [&mcp, properties = apply.inputSchema["properties"]](const json& args) {
		McpArgs::CheckFields(args, properties);
		const auto state = mcp.Session().GetPivotAnchorState();
		if (state.captureActive || state.editingActive || state.physicsActive)
			throw McpToolError("Finish anchor editing and stop physics preview before applying a transfer.");
		const bool confirm = McpArgs::Bool(args, "confirm", false);
		const bool confirmRisks = McpArgs::Bool(args, "confirmRisks", false);
		TransferPlan plan = BuildTransferPlan(mcp, args);
		const std::string expected = McpArgs::String(args, "planFingerprint");
		if (expected != plan.fingerprint)
			throw McpToolError("The project geometry or slider data changed after analysis. Run analyze_slider_transfer again.");
		if (!confirm)
			throw McpToolError("Set confirm=true only after reviewing the analysis.");
		if (plan.requiresRiskConfirmation && !confirmRisks)
			throw McpToolError("The analysis reports risks. Review riskReasons and set confirmRisks=true only if you accept them.");
		if (plan.batches.empty())
			throw McpToolError("The analysis contains no writable slider changes.");

		std::string snapshotName;
		try {
			snapshotName = mcp.Snapshots().SaveAutomatic(mcp, "apply_slider_transfer");
		}
		catch (const std::exception& error) {
			throw McpToolError("Could not create the automatic snapshot; no changes were made. " + std::string(error.what()));
		}
		if (snapshotName.empty())
			throw McpToolError("Could not create the automatic snapshot; no changes were made.");

		TransferStatusReport status;
		try {
			auto ops = mcp.Ops();
			// Host callbacks during checkpoint capture can invalidate the approved inputs.
			const auto checked = BuildTransferPlan(mcp, args, TransferPurpose::Verify);
			if (checked.fingerprint != expected || checked.source != plan.source ||
			    !std::equal(checked.targets.begin(), checked.targets.end(), plan.targets.begin(), plan.targets.end(),
			                [](const auto& a, const auto& b) { return a.shape == b.shape; })) {
				status.failure = "The project changed during snapshot capture. Analyze again.";
				auto rejected = status.Result(plan);
				rejected.data["autoSnapshot"] = snapshotName;
				return rejected;
			}
			ops.ApplySliderTransfer(plan.batches, plan.targets, plan.replace, status);
			if (status.restoredDeltas) {
				status.projectChanged = status.projectChanged || BuildTransferPlan(mcp, args, TransferPurpose::Verify).fingerprint != plan.fingerprint;
				if (status.projectChanged)
					status.failure += " Project changes remain. Use snapshot_restore with autoSnapshot to recover the original state.";
			}
			if (status.projectChanged)
				mcp.Session().SetPendingChanges();
			if (!status.restoredDeltas || status.projectChanged)
				mcp.Session().ApplyRefresh(status.refresh);
			mcp.Session().UpdateUndoTools();
		}
		catch (const std::exception& error) {
			status.failure = std::string("Transfer interrupted: ") + error.what();
			// A mutator may throw after changing a receiver but before returning its undo step.
			if (!status.projectChanged) {
				try {
					status.projectChanged = BuildTransferPlan(mcp, args, TransferPurpose::Verify).fingerprint != plan.fingerprint;
				}
				catch (const std::exception&) {
					// Keep the original error and checkpoint if the project cannot be inspected.
					status.projectChanged = status.writeAttempted;
					if (status.writeAttempted)
						status.failure += " Could not verify the project. Restore autoSnapshot before saving.";
				}
			}
			if (status.projectChanged) {
				mcp.Session().SetPendingChanges();
				try {
					mcp.Session().ApplyRefresh(status.refresh | RefreshFlags::Meshes | RefreshFlags::SliderData);
					mcp.Session().UpdateUndoTools();
				}
				catch (const std::exception&) {
					status.failure += " Refresh failed. Inspect the project before saving.";
				}
			}
		}
		auto result = status.Result(plan);
		result.data["autoSnapshot"] = snapshotName;
		return result;
	};
	mcp.AddTool(std::move(apply));
}
