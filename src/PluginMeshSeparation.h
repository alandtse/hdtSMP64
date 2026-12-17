#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <unordered_set>
#include <vector>

namespace hdt::meshsep
{
	struct Options
	{
		float threshold = 0.5f;
		float noise = 0.1f;
		std::uint32_t seed = 0;
		std::uint32_t smoothing = 0;
		bool splitWeights = false;
		std::function<int(const RE::BSFixedString&)> boneIndex;
		const std::unordered_set<std::uint64_t>* brokenPairs = nullptr;
	};

	constexpr std::uint64_t pairKey(int a, int b)
	{
		return (static_cast<std::uint64_t>(a < b ? a : b) << 32) | static_cast<std::uint32_t>(a < b ? b : a);
	}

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
		std::vector<std::uint8_t> dominant;
		std::vector<std::uint16_t> indices;
		std::vector<std::uint8_t> vertexData;
		std::uint32_t reweighted = 0;
		std::uint32_t mixedVertices = 0;
		struct BoneInfo
		{
			std::string name;
			int component = -1;
			int bone = -1;
			std::uint32_t vertices = 0;
		};
		std::vector<BoneInfo> bones;
		RE::BSTriShape* shape = nullptr;
	};

	struct AppliedShape
	{
		RE::NiPointer<RE::BSTriShape> shape;
		RE::NiPointer<RE::NiSkinInstance> skinInstance;
		RE::NiPointer<RE::NiSkinPartition> original;
		RE::NiPointer<RE::NiSkinPartition> current;
	};

	constexpr std::uint16_t kNoPiece = 0xFFFF;
	constexpr std::uint8_t kNoBone = 0xFF;

	std::vector<ShapeResult> analyze(RE::NiNode* root, const std::function<int(const RE::BSFixedString&)>& componentOf, const Options& options, const std::function<const RE::NiSkinPartition*(RE::BSTriShape*)>& originalPartition = {});

	bool applyToShape(RE::BSTriShape& shape, const ShapeResult& result, AppliedShape& record, std::vector<RE::NiPointer<RE::NiSkinPartition>>& retired);
	void restoreShape(AppliedShape& record, std::vector<RE::NiPointer<RE::NiSkinPartition>>& retired);
}
