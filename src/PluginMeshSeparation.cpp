#include "PluginMeshSeparation.h"

#include "NetImmerseUtils.h"
#include "hdtSkyrimSystem.h"

#include <algorithm>

namespace hdt::meshsep
{
	namespace
	{
		constexpr int kBonesPerVertex = 4;

		float halfToFloat(std::uint16_t half)
		{
			const std::uint32_t sign = (half >> 15) & 1u;
			const std::uint32_t exponent = (half >> 10) & 0x1Fu;
			const std::uint32_t mantissa = half & 0x3FFu;
			float value;
			if (exponent == 0) {
				value = std::ldexp(static_cast<float>(mantissa), -24);
			} else if (exponent == 31) {
				value = mantissa ? 0.0f : 65504.0f;
			} else {
				value = std::ldexp(static_cast<float>(mantissa | 0x400u), static_cast<int>(exponent) - 25);
			}
			return sign ? -value : value;
		}

		float noise(std::uint32_t vertex, std::uint32_t piece, std::uint32_t seed)
		{
			std::uint32_t h = vertex * 0x9E3779B1u ^ (piece + 1u) * 0x85EBCA6Bu ^ seed * 0xC2B2AE35u;
			h ^= h >> 15;
			h *= 0x2C1B3C6Du;
			h ^= h >> 12;
			h *= 0x297A2D39u;
			h ^= h >> 15;
			return static_cast<float>(h & 0xFFFFFFu) / static_cast<float>(0xFFFFFFu) * 2.0f - 1.0f;
		}

		void collect(RE::NiAVObject* object, std::vector<RE::BSTriShape*>& out)
		{
			if (!object) {
				return;
			}
			if (auto* shape = castBSTriShape(object); shape && shape->GetGeometryRuntimeData().skinInstance) {
				out.push_back(shape);
			}
			if (auto* node = object->AsNode()) {
				for (auto& child : node->GetChildren()) {
					collect(child.get(), out);
				}
			}
		}

		std::uint32_t boneDataOffset(std::uint64_t flags)
		{
			std::uint32_t offset = 0;
			if (flags & RE::BSGraphics::Vertex::Flags::VF_VERTEX) {
				offset += 16;
			}
			if (flags & RE::BSGraphics::Vertex::Flags::VF_UV) {
				offset += 4;
			}
			if (flags & RE::BSGraphics::Vertex::Flags::VF_UV_2) {
				offset += 4;
			}
			if (flags & RE::BSGraphics::Vertex::Flags::VF_NORMAL) {
				offset += 4;
			}
			if (flags & RE::BSGraphics::Vertex::Flags::VF_TANGENT) {
				offset += 4;
			}
			if (flags & RE::BSGraphics::Vertex::Flags::VF_COLORS) {
				offset += 4;
			}
			return offset;
		}

		void assignPieces(RE::BSTriShape& shape, const std::function<int(const RE::BSFixedString&)>& componentOf, const Options& options, ShapeResult& result)
		{
			RE::NiSkinInstance* skin = shape.GetGeometryRuntimeData().skinInstance.get();
			RE::NiSkinPartition* skinPartition = skin->skinPartition.get();
			auto& first = skinPartition->partitions[0];
			const std::uint8_t* block = first.buffData ? first.buffData->rawVertexData : nullptr;
			if (!block || !skin->skinData) {
				return;
			}
			const std::uint32_t vertexSize = first.vertexDesc.GetSize();
			const std::uint32_t boneOffset = boneDataOffset(first.vertexDesc.GetFlags());
			const std::uint32_t boneCount = skin->skinData->GetBoneCount();
			std::vector<int> localComponent(boneCount, -1);
			for (std::uint32_t i = 0; i < boneCount; ++i) {
				if (auto* node = skin->bones[i]) {
					localComponent[i] = componentOf(node->name);
				}
			}

			result.piece.assign(result.vertices, kNoPiece);
			const int bonesPerVertex = std::min<int>(first.bonesPerVertex, kBonesPerVertex);
			for (std::uint32_t v = 0; v < result.vertices; ++v) {
				const auto* data = reinterpret_cast<const SkyrimSystem::BoneData*>(block + static_cast<std::size_t>(v) * vertexSize + boneOffset);
				int components[kBonesPerVertex];
				float sums[kBonesPerVertex];
				int used = 0;
				for (int k = 0; k < bonesPerVertex; ++k) {
					const std::uint8_t local = data->boneIndices[k];
					const int component = local < boneCount ? localComponent[local] : -1;
					if (component < 0) {
						continue;
					}
					const float weight = std::max(0.0f, halfToFloat(data->boneWeights[k]));
					int slot = 0;
					while (slot < used && components[slot] != component) {
						++slot;
					}
					if (slot == used) {
						components[used] = component;
						sums[used++] = 0.0f;
					}
					sums[slot] += weight;
				}
				float best = -1.0f;
				for (int slot = 0; slot < used; ++slot) {
					const float score = sums[slot] + noise(v, static_cast<std::uint32_t>(components[slot]), options.seed) * options.noise;
					if (score > best) {
						best = score;
						result.piece[v] = static_cast<std::uint16_t>(components[slot]);
					}
				}
			}
		}
	}

	std::vector<ShapeResult> analyze(RE::NiNode* root, const std::function<int(const RE::BSFixedString&)>& componentOf, const Options& options)
	{
		std::vector<ShapeResult> results;
		std::vector<RE::BSTriShape*> shapes;
		collect(root, shapes);
		for (auto* shape : shapes) {
			RE::NiSkinPartition* skinPartition = shape->GetGeometryRuntimeData().skinInstance->skinPartition.get();
			if (!skinPartition || skinPartition->partitions.size() == 0) {
				continue;
			}
			ShapeResult result;
			result.name = shape->name.c_str();
			result.vertices = skinPartition->vertexCount;
			result.runtimeTriangles = shape->GetTrishapeRuntimeData().triangleCount;
			result.partitions = static_cast<std::uint32_t>(skinPartition->partitions.size());
			result.geometryType = static_cast<std::uint32_t>(shape->GetType().get());
			result.rendererData = reinterpret_cast<std::uintptr_t>(shape->GetGeometryRuntimeData().rendererData);
			result.partitionBuffer = reinterpret_cast<std::uintptr_t>(skinPartition->partitions[0].buffData);
			for (std::uint32_t p = 0; p < skinPartition->partitions.size(); ++p) {
				result.triangles += skinPartition->partitions[p].triangles;
			}
			assignPieces(*shape, componentOf, options, result);
			if (result.piece.empty()) {
				results.push_back(std::move(result));
				continue;
			}

			std::vector<std::uint8_t> seen(0x10000, 0);
			for (auto piece : result.piece) {
				if (piece != kNoPiece && !seen[piece]) {
					seen[piece] = 1;
					++result.pieces;
				}
			}

			const bool single = skinPartition->partitions.size() == 1;
			if (single) {
				result.indices.reserve(static_cast<std::size_t>(result.triangles) * 3);
			}
			for (std::uint32_t p = 0; p < skinPartition->partitions.size(); ++p) {
				auto& partition = skinPartition->partitions[p];
				for (std::uint32_t t = 0; t < partition.triangles; ++t) {
					const std::uint16_t a = partition.triList[t * 3];
					const std::uint16_t b = partition.triList[t * 3 + 1];
					const std::uint16_t c = partition.triList[t * 3 + 2];
					bool spans = false;
					std::uint16_t first = kNoPiece;
					for (const auto vertex : { a, b, c }) {
						const auto piece = vertex < result.piece.size() ? result.piece[vertex] : kNoPiece;
						if (piece == kNoPiece) {
							continue;
						}
						if (first == kNoPiece) {
							first = piece;
						} else if (piece != first) {
							spans = true;
						}
					}
					result.dropped += spans ? 1 : 0;
					if (single) {
						result.indices.push_back(spans ? 0 : a);
						result.indices.push_back(spans ? 0 : b);
						result.indices.push_back(spans ? 0 : c);
					}
				}
			}
			if (!single) {
				result.blocker = "partitions";
			} else if (result.geometryType != static_cast<std::uint32_t>(RE::BSGeometry::Type::kTriShape)) {
				result.blocker = "type";
			} else if (!result.rendererData) {
				result.blocker = "renderData";
			} else if (result.runtimeTriangles != result.triangles) {
				result.blocker = "triangleCount";
			}
			result.swappable = !*result.blocker;
			if (!result.swappable) {
				result.indices.clear();
			}
			results.push_back(std::move(result));
		}
		return results;
	}
}
