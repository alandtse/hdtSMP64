#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace hdt::meshsep
{
	struct Options
	{
		float threshold = 0.5f;
		float noise = 0.1f;
		std::uint32_t seed = 0;
	};

	struct ShapeResult
	{
		std::string name;
		std::uint32_t vertices = 0;
		std::uint32_t triangles = 0;
		std::uint32_t runtimeTriangles = 0;
		std::uint32_t partitions = 0;
		std::uint32_t geometryType = 0;
		std::uintptr_t rendererData = 0;
		std::uintptr_t partitionBuffer = 0;
		std::uint32_t pieces = 0;
		std::uint32_t dropped = 0;
		bool swappable = false;
		const char* blocker = "";
		std::vector<std::uint16_t> piece;
		std::vector<std::uint16_t> indices;
	};

	constexpr std::uint16_t kNoPiece = 0xFFFF;

	std::vector<ShapeResult> analyze(RE::NiNode* root, const std::function<int(const RE::BSFixedString&)>& componentOf, const Options& options);
}
