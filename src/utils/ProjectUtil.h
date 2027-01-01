/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#pragma once

#include <string>

namespace ProjectUtil {
	/// Get the project path with directory existence checks.
	/// If ProjectPath config is set and exists, returns it.
	/// Otherwise, checks fallback paths in order:
	///   1. AppDir, if it has a SliderSets folder
	///   2. GameDataPath/CalienteTools/BodySlide
	///   3. GameDataPath/Tools/BodySlide
	/// Falls back to AppDir if no configured path and no fallback exists.
	std::string GetProjectPath();

	/// Shared initial directory for Outfit Studio tool preset dialogs.
	/// Fall back to the project root if ToolPresets cannot be created.
	std::string GetToolPresetPath();
} // namespace ProjectUtil
