/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#pragma once

#include <string>
#include <vector>

struct PivotAnchorInfo {
	std::string shapeName;
	int vertexIndex = -1;
	float radius = 0.0f;
};

struct PivotAnchorState {
	std::vector<PivotAnchorInfo> anchors;
	int selectedIndex = -1;
	bool individualOrigins = false;
	bool normalOrientation = false;
	bool showOriginAxes = false;
	bool gizmoXMirror = false;
	float markerTransparency = 0.5f;
	// Read-only: true while the user is picking anchors in the viewport.
	bool captureActive = false;
	bool editingActive = false;
	bool physicsActive = false;
};
