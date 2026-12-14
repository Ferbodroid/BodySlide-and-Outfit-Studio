/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#include "OutfitStudioMcp.h"
#include "McpHelpers.h"
#include "project/StudioSession.h"

#include <utility>

using nlohmann::json;

namespace {

json PivotAnchorStateToJson(const PivotAnchorState& state) {
	json anchors = json::array();
	for (const auto& anchor : state.anchors)
		anchors.push_back({
			{"shape", anchor.shapeName},
			{"vertex", anchor.vertexIndex},
			{"radius", anchor.radius}
		});

	return {
		{"anchors", anchors},
		{"selected", state.selectedIndex},
		{"individualOrigins", state.individualOrigins},
		{"normalOrientation", state.normalOrientation},
		{"showOriginAxes", state.showOriginAxes},
		{"gizmoXMirror", state.gizmoXMirror},
		{"markerTransparency", state.markerTransparency},
		{"captureActive", state.captureActive}
	};
}

} // namespace

void AddPivotAnchorTools(OutfitStudioMcp& mcp) {
	IStudioSession* session = &mcp.Session();

	McpTool get;
	get.name = "get_pivot_anchors";
	get.description =
		"Returns the committed pivot anchors of the viewport's anchored transform gizmo and its settings. "
		"Each anchor is a shape name, vertex index and influence radius. captureActive is true while the user "
		"is picking anchors; in that case the returned list is the last committed set.";
	get.readOnly = true;
	get.handler = [session](const json&) {
		McpToolResult result;
		result.data = PivotAnchorStateToJson(session->GetPivotAnchorState());
		return result;
	};
	mcp.AddTool(std::move(get));

	McpTool set;
	set.name = "set_pivot_anchor_state";
	set.description =
		"Sets committed pivot anchors directly by shape name and vertex index, without mouse picking. "
		"An empty anchors array clears them. Each anchor can include a radius (default 0). "
		"Optional settings change Individual Origins, normal-aligned axes, local origin axes visibility, "
		"gizmo X Mirror and marker transparency. Omitted settings stay unchanged. Individual Origins needs "
		"a positive radius on at least one anchor before a transform can start. Refuses while viewport anchor "
		"picking, animation playback or physics preview pumping is active. selected is the zero-based anchor "
		"index, or -1 for none.";
	const json anchorSchema = {
		{"type", "object"},
		{"properties", {
			{"shape", McpProp("string", "Exact shape name in the open project")},
			{"vertex", McpProp("integer", "Zero-based vertex index on that shape")},
			{"radius", McpProp("number", "Influence radius in NIF units, from 0 to 1000; default 0")}
		}},
		{"required", {"shape", "vertex"}},
		{"additionalProperties", false}
	};
	set.inputSchema = McpSchema({
		{"anchors", {{"type", "array"}, {"items", anchorSchema}, {"description", "New committed anchors. Empty clears all."}}},
		{"selected", McpProp("integer", "Selected anchor index, or -1 for none")},
		{"individualOrigins", McpProp("boolean", "Use an independent transform origin for each anchor")},
		{"normalOrientation", McpProp("boolean", "Align the gizmo axes to anchor surface normals")},
		{"showOriginAxes", McpProp("boolean", "Show local axes at the pivot anchors")},
		{"gizmoXMirror", McpProp("boolean", "Mirror gizmo transforms across the model X plane")},
		{"markerTransparency", McpProp("number", "Anchor marker transparency from 0 (opaque) to 1 (transparent)")}
	});
	set.inputSchema["additionalProperties"] = false;
	set.inputSchema["minProperties"] = 1;
	auto& properties = set.inputSchema["properties"];
	properties["markerTransparency"].update({{"minimum", 0}, {"maximum", 1}});
	properties["selected"]["minimum"] = -1;
	auto& fields = properties["anchors"]["items"]["properties"];
	fields["vertex"]["minimum"] = 0;
	fields["radius"].update({{"minimum", 0}, {"maximum", 1000}});
	set.handler = [session, properties](const json& args) {
		McpArgs::CheckFields(args, properties);
		if (args.empty())
			throw McpToolError("Give anchors or at least one setting to change.");

		PivotAnchorState state = session->GetPivotAnchorState();
		if (const json* anchors = McpArgs::Find(args, "anchors")) {
			if (!anchors->is_array())
				McpArgs::Wrong("anchors", "an array of anchor objects");
			state.anchors.clear();
			for (const auto& item : *anchors) {
				if (!item.is_object() || !item.contains("shape") || !item["shape"].is_string()
					|| !item.contains("vertex") || !item["vertex"].is_number_integer())
					McpArgs::Wrong("anchors", "an array of objects with shape and vertex");
				McpArgs::CheckFields(item, properties["anchors"]["items"]["properties"]);
				PivotAnchorInfo anchor;
				anchor.shapeName = item["shape"].get<std::string>();
				anchor.vertexIndex = McpArgs::Index(item["vertex"], "vertex");
				if (item.contains("radius")) {
					if (!item["radius"].is_number())
						McpArgs::Wrong("anchors", "anchor objects with a numeric radius");
					const double radius = item["radius"].get<double>();
					if (!(radius >= 0 && radius <= 1000))
						McpArgs::Wrong("radius", "between 0 and 1000");
					anchor.radius = static_cast<float>(radius);
				}
				state.anchors.push_back(std::move(anchor));
			}
			if (!McpArgs::Has(args, "selected"))
				state.selectedIndex = -1;
		}
		if (McpArgs::Has(args, "selected"))
			state.selectedIndex = McpArgs::Index(args["selected"], "selected", -1);
		if (McpArgs::Has(args, "individualOrigins"))
			state.individualOrigins = McpArgs::Bool(args, "individualOrigins", state.individualOrigins);
		if (McpArgs::Has(args, "normalOrientation"))
			state.normalOrientation = McpArgs::Bool(args, "normalOrientation", state.normalOrientation);
		if (McpArgs::Has(args, "showOriginAxes"))
			state.showOriginAxes = McpArgs::Bool(args, "showOriginAxes", state.showOriginAxes);
		if (McpArgs::Has(args, "gizmoXMirror"))
			state.gizmoXMirror = McpArgs::Bool(args, "gizmoXMirror", state.gizmoXMirror);
		if (McpArgs::Has(args, "markerTransparency")) {
			const double transparency = McpArgs::Number(args, "markerTransparency");
			if (!(transparency >= 0 && transparency <= 1))
				McpArgs::Wrong("markerTransparency", "between 0 and 1");
			state.markerTransparency = static_cast<float>(transparency);
		}

		std::string error;
		if (!session->SetPivotAnchorState(state, error))
			throw McpToolError(error.empty() ? "The viewport rejected the pivot anchor state." : error);

		McpToolResult result;
		result.data = PivotAnchorStateToJson(session->GetPivotAnchorState());
		return result;
	};
	mcp.AddTool(std::move(set));
}
