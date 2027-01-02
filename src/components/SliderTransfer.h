/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#pragma once

#include "MeshAnalysis.h"

namespace MeshAnalysis {

enum class TransferMode { Move, Anchored, Centroid };

struct TransferFit {
	size_t samples = 0;
	size_t assigned = 0;
	double rms = 0;
	double maximum = 0;
	double motionRms = 0;
	bool NeedsReview() const { return rms > nifly::EPSILON && rms > 0.25 * motionRms; }
};

struct RigidMotion {
	nifly::Vector3 pivot, movement;
	SimilarityTransform turn;
	TransferFit fit;
	nifly::Vector3 Delta(const nifly::Vector3& point) const;
};

std::vector<int> DetectTransferAnchors(const std::vector<nifly::Vector3>& source, const std::vector<nifly::Vector3>& target, bool paired);
bool AssignTransferParts(const std::vector<nifly::Vector3>& target,
						 const std::vector<nifly::Triangle>& triangles,
						 const std::vector<nifly::Vector3>& pivots,
						 std::vector<size_t>& owner,
						 std::vector<size_t>* selectionCounts = nullptr);
// Report each stationary anchor group whose previous morph will be removed.
bool TransferChanges(const std::vector<nifly::Vector3>& points,
					 const std::vector<size_t>& groups,
					 const std::vector<RigidMotion>& motions,
					 const nifly::MatTransform& toLocal,
					 const std::vector<nifly::Vector3>& previous,
					 bool replace,
					 double& rms,
					 std::vector<size_t>& clearedGroups,
					 std::unordered_map<uint16_t, nifly::Vector3>* changes = nullptr);
// One analysis borrows the unchanged rest mesh. Only topology and group
// membership are shared. Each slider can require a different patch radius.
class TransferSource {
	const std::vector<nifly::Vector3>& body;
	const std::vector<nifly::Triangle>& surface;
	std::vector<int> anchors;
	bool master;
	bool allowScale;
	std::vector<size_t> groups;
	std::vector<std::vector<int>> neighbors;

public:
	TransferSource(const std::vector<nifly::Vector3>& points, const std::vector<nifly::Triangle>& triangles, const std::vector<int>& vertices, bool manual, bool uniformScale = false)
		: body(points)
		, surface(triangles)
		, anchors(vertices)
		, master(manual)
		, allowScale(uniformScale) {}

	bool Fit(const std::vector<nifly::Vector3>& delta, TransferMode mode, std::vector<RigidMotion>& motions);
};

bool FitTransfer(const std::vector<nifly::Vector3>& body,
				 const std::vector<nifly::Triangle>& surface,
				 const std::vector<nifly::Vector3>& delta,
				 const std::vector<int>& anchors,
				 TransferMode mode,
				 bool master,
				 std::vector<RigidMotion>& motions);

// All inputs in one coordinate space. Output is the desired morph, independent of existing target data.
bool TransferRigidSlider(const std::vector<nifly::Vector3>& body,
						 const std::vector<nifly::Triangle>& surface,
						 const std::vector<nifly::Vector3>& delta,
						 const std::vector<int>& anchors,
						 const std::vector<nifly::Vector3>& target,
						 const std::vector<nifly::Triangle>& triangles,
						 TransferMode mode,
						 std::vector<nifly::Vector3>& desired,
						 std::vector<TransferFit>& fits);
} // namespace MeshAnalysis
