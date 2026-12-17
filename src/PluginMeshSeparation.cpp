#include "PluginMeshSeparation.h"

#include "NetImmerseUtils.h"
#include "hdtSkyrimSystem.h"

#include <DirectXPackedVector.h>

#include <algorithm>
#include <cstring>
#include <intrin.h>

namespace hdt::meshsep
{
	namespace
	{
		constexpr int kBonesPerVertex = 4;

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

		std::vector<int> boneComponents(const RE::NiSkinInstance& skin, const std::function<int(const RE::BSFixedString&)>& componentOf)
		{
			const std::uint32_t boneCount = skin.skinData ? skin.skinData->GetBoneCount() : 0;
			std::vector<int> localComponent(boneCount, -1);
			for (std::uint32_t i = 0; i < boneCount; ++i) {
				if (auto* node = skin.bones[i]) {
					localComponent[i] = componentOf(node->name);
				}
			}
			return localComponent;
		}

		bool apart(const ShapeResult& result, const Options& options, std::uint8_t a, std::uint8_t b)
		{
			if (a == b || a >= result.bones.size() || b >= result.bones.size()) {
				return false;
			}
			const auto& boneA = result.bones[a];
			const auto& boneB = result.bones[b];
			if (boneA.component < 0 || boneB.component < 0) {
				return false;
			}
			if (boneA.component != boneB.component) {
				return true;
			}
			return options.brokenPairs && boneA.bone >= 0 && boneB.bone >= 0 && options.brokenPairs->count(pairKey(boneA.bone, boneB.bone)) != 0;
		}

		void splitVertexWeights(const RE::NiSkinPartition::Partition& first, const std::vector<int>& localComponent, const Options& options, ShapeResult& result)
		{
			RE::BSGraphics::VertexDesc vertexDesc = first.vertexDesc;
			const std::uint32_t vertexSize = vertexDesc.GetSize();
			const std::uint32_t boneOffset = vertexDesc.GetAttributeOffset(RE::BSGraphics::Vertex::Attribute::VA_SKINNING);
			const int bonesPerVertex = std::min<int>(first.bonesPerVertex, kBonesPerVertex);
			const std::size_t bytes = static_cast<std::size_t>(result.vertices) * vertexSize;
			std::vector<std::uint8_t> data(first.buffData->rawVertexData, first.buffData->rawVertexData + bytes);
			for (std::uint32_t v = 0; v < result.vertices; ++v) {
				if (result.piece[v] == kNoPiece) {
					continue;
				}
				auto* bone = reinterpret_cast<SkyrimSystem::BoneData*>(data.data() + static_cast<std::size_t>(v) * vertexSize + boneOffset);
				float weights[kBonesPerVertex];
				float total = 0.0f;
				float kept = 0.0f;
				bool drops = false;
				for (int k = 0; k < bonesPerVertex; ++k) {
					weights[k] = std::max(0.0f, DirectX::PackedVector::XMConvertHalfToFloat(bone->boneWeights[k]));
					total += weights[k];
					const std::uint8_t local = bone->boneIndices[k];
					const int component = local < localComponent.size() ? localComponent[local] : -1;
					if (component >= 0 && (component != result.piece[v] || apart(result, options, result.dominant[v], local))) {
						weights[k] = 0.0f;
						drops = true;
					}
					kept += weights[k];
				}
				if (!drops || kept <= 0.0f) {
					continue;
				}
				const float scale = total / kept;
				for (int k = 0; k < bonesPerVertex; ++k) {
					bone->boneWeights[k] = DirectX::PackedVector::XMConvertFloatToHalf(weights[k] * scale);
				}
				++result.reweighted;
			}
			if (result.reweighted) {
				result.vertexData = std::move(data);
			}
		}

		void assignPieces(RE::BSTriShape& shape, const RE::NiSkinPartition::Partition& first, const std::function<int(const RE::BSFixedString&)>& componentOf, const Options& options, ShapeResult& result)
		{
			RE::NiSkinInstance* skin = shape.GetGeometryRuntimeData().skinInstance.get();
			const std::uint8_t* block = first.buffData ? first.buffData->rawVertexData : nullptr;
			if (!block || !skin->skinData) {
				return;
			}
			RE::BSGraphics::VertexDesc vertexDesc = first.vertexDesc;
			const std::uint32_t vertexSize = vertexDesc.GetSize();
			const std::uint32_t boneOffset = vertexDesc.GetAttributeOffset(RE::BSGraphics::Vertex::Attribute::VA_SKINNING);
			const std::uint32_t boneCount = skin->skinData->GetBoneCount();
			const std::vector<int> localComponent = boneComponents(*skin, componentOf);

			result.bones.resize(boneCount);
			for (std::uint32_t i = 0; i < boneCount; ++i) {
				result.bones[i].component = localComponent[i];
				if (auto* node = skin->bones[i]) {
					result.bones[i].name = node->name.c_str();
					if (options.boneIndex) {
						result.bones[i].bone = options.boneIndex(node->name);
					}
				}
			}
			result.piece.assign(result.vertices, kNoPiece);
			result.dominant.assign(result.vertices, kNoBone);
			const int bonesPerVertex = std::min<int>(first.bonesPerVertex, kBonesPerVertex);
			for (std::uint32_t v = 0; v < result.vertices; ++v) {
				const auto* data = reinterpret_cast<const SkyrimSystem::BoneData*>(block + static_cast<std::size_t>(v) * vertexSize + boneOffset);
				int components[kBonesPerVertex];
				float sums[kBonesPerVertex];
				int used = 0;
				float heaviest = 0.0f;
				for (int k = 0; k < bonesPerVertex; ++k) {
					const std::uint8_t local = data->boneIndices[k];
					const int component = local < boneCount ? localComponent[local] : -1;
					if (component < 0) {
						continue;
					}
					const float weight = std::max(0.0f, DirectX::PackedVector::XMConvertHalfToFloat(data->boneWeights[k]));
					if (weight > heaviest || result.dominant[v] == kNoBone) {
						heaviest = weight;
						result.dominant[v] = local;
					}
					if (weight > 0.0f) {
						++result.bones[local].vertices;
					}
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
				if (used > 1) {
					++result.mixedVertices;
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

		void smoothPieces(std::vector<std::uint16_t>& piece, const std::uint16_t* indices, std::size_t triangles, std::uint32_t passes)
		{
			const std::size_t vertexCount = piece.size();
			std::vector<std::uint32_t> start(vertexCount + 1, 0);
			for (std::size_t i = 0; i < triangles * 3; ++i) {
				if (indices[i] < vertexCount) {
					start[indices[i] + 1] += 2;
				}
			}
			for (std::size_t v = 0; v < vertexCount; ++v) {
				start[v + 1] += start[v];
			}
			std::vector<std::uint32_t> fill(start.begin(), start.end() - 1);
			std::vector<std::uint16_t> neighbours(start[vertexCount]);
			for (std::size_t t = 0; t < triangles; ++t) {
				for (int corner = 0; corner < 3; ++corner) {
					const std::uint16_t v = indices[t * 3 + corner];
					if (v >= vertexCount) {
						continue;
					}
					neighbours[fill[v]++] = indices[t * 3 + (corner + 1) % 3];
					neighbours[fill[v]++] = indices[t * 3 + (corner + 2) % 3];
				}
			}
			std::vector<std::uint16_t> next(piece);
			std::vector<std::pair<std::uint16_t, std::uint32_t>> votes;
			for (std::uint32_t pass = 0; pass < passes; ++pass) {
				for (std::size_t v = 0; v < vertexCount; ++v) {
					if (piece[v] == kNoPiece) {
						continue;
					}
					votes.assign(1, { piece[v], 1u });
					for (std::uint32_t i = start[v]; i < fill[v]; ++i) {
						const std::uint16_t neighbour = piece[neighbours[i]];
						if (neighbour == kNoPiece) {
							continue;
						}
						auto found = std::find_if(votes.begin(), votes.end(), [neighbour](const auto& vote) { return vote.first == neighbour; });
						if (found == votes.end()) {
							votes.push_back({ neighbour, 1u });
						} else {
							++found->second;
						}
					}
					auto best = votes.begin();
					for (auto it = votes.begin(); it != votes.end(); ++it) {
						if (it->second > best->second) {
							best = it;
						}
					}
					next[v] = best->first;
				}
				piece = next;
			}
		}

		void incrementRef(volatile std::uint32_t& refCount)
		{
			_InterlockedIncrement(reinterpret_cast<volatile long*>(&refCount));
		}

		void decrementRef(volatile std::uint32_t& refCount)
		{
			_InterlockedDecrement(reinterpret_cast<volatile long*>(&refCount));
		}

		template <class T>
		void freeIf(T*& pointer)
		{
			if (pointer) {
				RE::free(pointer);
				pointer = nullptr;
			}
		}

		void freePartitionArrays(RE::NiSkinPartition::Partition& partition)
		{
			freeIf(partition.bones);
			freeIf(partition.weights);
			freeIf(partition.vertexMap);
			freeIf(partition.bonePalette);
			freeIf(partition.triList);
			freeIf(partition.stripLengths);
		}

		template <class T>
		bool copyArray(const T* source, std::size_t count, T*& out)
		{
			out = nullptr;
			if (!source) {
				return true;
			}
			const std::size_t bytes = count * sizeof(T);
			auto* copy = static_cast<T*>(RE::malloc(bytes ? bytes : 1));
			if (!copy) {
				return false;
			}
			if (bytes) {
				std::memcpy(copy, source, bytes);
			}
			out = copy;
			return true;
		}

		bool copyPartition(const RE::NiSkinPartition::Partition& source, RE::NiSkinPartition::Partition& target)
		{
			std::memcpy(&target, &source, sizeof(target));
			target.bones = nullptr;
			target.weights = nullptr;
			target.vertexMap = nullptr;
			target.bonePalette = nullptr;
			target.triList = nullptr;
			target.stripLengths = nullptr;
			target.buffData = nullptr;
			const std::size_t vertexCount = target.vertices;
			const std::size_t weightedCount = static_cast<std::size_t>(target.bonesPerVertex) * vertexCount;
			if (!copyArray(source.bones, target.numBones, target.bones) ||
				!copyArray(source.weights, weightedCount, target.weights) ||
				!copyArray(source.vertexMap, vertexCount, target.vertexMap) ||
				!copyArray(source.bonePalette, weightedCount, target.bonePalette)) {
				return false;
			}
			if (target.strips == 0) {
				return copyArray(source.triList, static_cast<std::size_t>(target.triangles) * 3, target.triList);
			}
			return copyArray(source.stripLengths, target.strips, target.stripLengths);
		}

		void discardTriShape(RE::BSGraphics::TriShape* triShape)
		{
			if (!triShape) {
				return;
			}
			if (triShape->indexBuffer) {
				reinterpret_cast<::ID3D11Buffer*>(triShape->indexBuffer)->Release();
			}
			if (triShape->vertexBuffer) {
				reinterpret_cast<::ID3D11Buffer*>(triShape->vertexBuffer)->Release();
			}
			if (triShape->rawVertexData) {
				RE::free(triShape->rawVertexData);
			}
			if (triShape->rawIndexData) {
				RE::free(triShape->rawIndexData);
			}
			RE::free(triShape);
		}

		RE::BSGraphics::TriShape* createTriShape(const RE::NiSkinPartition::Partition& source, const std::vector<std::uint16_t>& indices, const std::vector<std::uint8_t>& vertexData)
		{
			const auto* sourceBuffer = source.buffData;
			if (!sourceBuffer || !sourceBuffer->vertexBuffer || !sourceBuffer->rawVertexData || !sourceBuffer->indexBuffer) {
				return nullptr;
			}
			const std::size_t indexCount = static_cast<std::size_t>(source.triangles) * 3;
			if (indices.size() != indexCount) {
				return nullptr;
			}
			auto* device = reinterpret_cast<::ID3D11Device*>(RE::BSGraphics::Renderer::GetDevice());
			if (!device) {
				return nullptr;
			}
			const std::size_t indexBytes = indexCount * sizeof(std::uint16_t);
			D3D11_BUFFER_DESC desc{};
			desc.ByteWidth = static_cast<UINT>(indexBytes);
			desc.Usage = D3D11_USAGE_DEFAULT;
			desc.BindFlags = D3D11_BIND_INDEX_BUFFER;
			D3D11_SUBRESOURCE_DATA initial{};
			initial.pSysMem = indices.data();
			::ID3D11Buffer* indexBuffer = nullptr;
			if (FAILED(device->CreateBuffer(&desc, &initial, &indexBuffer)) || !indexBuffer) {
				if (indexBuffer) {
					indexBuffer->Release();
				}
				return nullptr;
			}
			RE::BSGraphics::VertexDesc vertexDesc = source.vertexDesc;
			const std::uint32_t stride = vertexDesc.GetSize();
			const bool ownVertices = !vertexData.empty();
			if (ownVertices && (stride == 0 || vertexData.size() % stride != 0)) {
				indexBuffer->Release();
				return nullptr;
			}
			const std::size_t vertexBytes = ownVertices ? vertexData.size() : static_cast<std::size_t>(source.vertices) * stride;
			std::uint8_t* rawVertexData = nullptr;
			if (vertexBytes) {
				rawVertexData = static_cast<std::uint8_t*>(RE::malloc(vertexBytes));
				if (!rawVertexData) {
					indexBuffer->Release();
					return nullptr;
				}
				std::memcpy(rawVertexData, ownVertices ? vertexData.data() : sourceBuffer->rawVertexData, vertexBytes);
			}
			::ID3D11Buffer* vertexBuffer = reinterpret_cast<::ID3D11Buffer*>(sourceBuffer->vertexBuffer);
			if (ownVertices) {
				D3D11_BUFFER_DESC vertexDescD3d{};
				vertexDescD3d.ByteWidth = static_cast<UINT>(vertexBytes);
				vertexDescD3d.Usage = D3D11_USAGE_DEFAULT;
				vertexDescD3d.BindFlags = D3D11_BIND_VERTEX_BUFFER;
				D3D11_SUBRESOURCE_DATA vertexInitial{};
				vertexInitial.pSysMem = vertexData.data();
				vertexBuffer = nullptr;
				if (FAILED(device->CreateBuffer(&vertexDescD3d, &vertexInitial, &vertexBuffer)) || !vertexBuffer) {
					if (vertexBuffer) {
						vertexBuffer->Release();
					}
					freeIf(rawVertexData);
					indexBuffer->Release();
					return nullptr;
				}
			} else {
				vertexBuffer->AddRef();
			}
			auto* rawIndexData = static_cast<std::uint16_t*>(RE::malloc(indexBytes));
			if (!rawIndexData) {
				freeIf(rawVertexData);
				indexBuffer->Release();
				return nullptr;
			}
			std::memcpy(rawIndexData, indices.data(), indexBytes);
			auto* triShape = static_cast<RE::BSGraphics::TriShape*>(RE::malloc(sizeof(RE::BSGraphics::TriShape)));
			if (!triShape) {
				freeIf(rawIndexData);
				freeIf(rawVertexData);
				vertexBuffer->Release();
				indexBuffer->Release();
				return nullptr;
			}
			triShape->vertexBuffer = reinterpret_cast<RE::ID3D11Buffer*>(vertexBuffer);
			triShape->indexBuffer = reinterpret_cast<RE::ID3D11Buffer*>(indexBuffer);
			triShape->vertexDesc = vertexDesc;
			triShape->refCount = 1;
			triShape->pad1C = 0;
			triShape->rawVertexData = rawVertexData;
			triShape->rawIndexData = rawIndexData;
			return triShape;
		}

		RE::NiPointer<RE::NiSkinPartition> buildCopy(const RE::NiSkinPartition& original, const std::vector<std::uint16_t>& indices, const std::vector<std::uint8_t>& vertexData)
		{
			const std::size_t count = original.partitions.size();
			if (count == 0) {
				return {};
			}
			auto* copy = static_cast<RE::NiSkinPartition*>(RE::malloc(sizeof(RE::NiSkinPartition)));
			if (!copy) {
				return {};
			}
			std::memcpy(copy, &original, sizeof(RE::NiSkinPartition));
			copy->_refCount = 0;
			copy->_pad0C = 0;
			const std::size_t blockBytes = sizeof(std::size_t) + count * sizeof(RE::NiSkinPartition::Partition);
			auto* block = static_cast<std::uint8_t*>(RE::malloc(blockBytes));
			if (!block) {
				RE::free(copy);
				return {};
			}
			*reinterpret_cast<std::size_t*>(block) = count;
			auto* partitions = reinterpret_cast<RE::NiSkinPartition::Partition*>(block + sizeof(std::size_t));
			std::memset(partitions, 0, count * sizeof(RE::NiSkinPartition::Partition));
			*reinterpret_cast<RE::NiSkinPartition::Partition**>(&copy->partitions) = partitions;
			copy->numPartitions = static_cast<std::uint32_t>(count);
			RE::BSGraphics::TriShape* newTriShape = nullptr;
			const auto cleanup = [&]() {
				for (std::size_t i = 0; i < count; ++i) {
					auto& partition = partitions[i];
					freePartitionArrays(partition);
					if (partition.buffData) {
						if (partition.buffData == newTriShape) {
							discardTriShape(newTriShape);
							newTriShape = nullptr;
						} else {
							decrementRef(partition.buffData->refCount);
						}
						partition.buffData = nullptr;
					}
				}
				RE::free(block);
				RE::free(copy);
			};
			for (std::size_t i = 0; i < count; ++i) {
				const auto& source = original.partitions[i];
				auto& target = partitions[i];
				if (!copyPartition(source, target)) {
					cleanup();
					return {};
				}
				if (i == 0) {
					newTriShape = createTriShape(source, indices, vertexData);
					if (!newTriShape) {
						cleanup();
						return {};
					}
					target.buffData = newTriShape;
				} else if (source.buffData) {
					incrementRef(source.buffData->refCount);
					target.buffData = source.buffData;
				}
			}
			RE::NiPointer<RE::NiSkinPartition> result(copy);
			return result;
		}
	}

	std::vector<ShapeResult> analyze(RE::NiNode* root, const std::function<int(const RE::BSFixedString&)>& componentOf, const Options& options, const std::function<const RE::NiSkinPartition*(RE::BSTriShape*)>& originalPartition)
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
			result.shape = shape;
			result.vertices = skinPartition->vertexCount;
			result.runtimeTriangles = shape->GetTrishapeRuntimeData().triangleCount;
			result.partitions = static_cast<std::uint32_t>(skinPartition->partitions.size());
			result.geometryType = static_cast<std::uint32_t>(shape->GetType().get());
			result.rendererData = reinterpret_cast<std::uintptr_t>(shape->GetGeometryRuntimeData().rendererData);
			result.partitionBuffer = reinterpret_cast<std::uintptr_t>(skinPartition->partitions[0].buffData);
			for (std::uint32_t p = 0; p < skinPartition->partitions.size(); ++p) {
				result.triangles += skinPartition->partitions[p].triangles;
			}
			const RE::NiSkinPartition* indexPartition = originalPartition ? originalPartition(shape) : nullptr;
			const bool single = skinPartition->partitions.size() == 1;
			const auto& pieceSource = indexPartition && indexPartition->partitions.size() > 0 ? indexPartition->partitions[0] : skinPartition->partitions[0];
			assignPieces(*shape, pieceSource, componentOf, options, result);
			if (result.piece.empty()) {
				result.blocker = "buffer";
				results.push_back(std::move(result));
				continue;
			}
			if (single && options.smoothing > 0) {
				const auto& source = indexPartition && indexPartition->partitions.size() == 1 ? indexPartition->partitions[0] : skinPartition->partitions[0];
				if (source.buffData && source.buffData->rawIndexData) {
					smoothPieces(result.piece, source.buffData->rawIndexData, skinPartition->partitions[0].triangles, std::min<std::uint32_t>(options.smoothing, 16));
				}
			}
			if (single && options.splitWeights && pieceSource.buffData && pieceSource.buffData->rawVertexData) {
				splitVertexWeights(pieceSource, boneComponents(*shape->GetGeometryRuntimeData().skinInstance, componentOf), options, result);
			}
			std::vector<std::uint8_t> seen(0x10000, 0);
			for (auto piece : result.piece) {
				if (piece != kNoPiece && !seen[piece]) {
					seen[piece] = 1;
					++result.pieces;
				}
			}
			if (single) {
				result.indices.reserve(static_cast<std::size_t>(result.triangles) * 3);
			}
			for (std::uint32_t p = 0; p < skinPartition->partitions.size(); ++p) {
				const auto& partition = skinPartition->partitions[p];
				const RE::NiSkinPartition::Partition* indexSource = &partition;
				if (indexPartition && p < indexPartition->partitions.size()) {
					indexSource = &indexPartition->partitions[p];
				}
				const std::uint16_t* indexList = indexSource->buffData ? indexSource->buffData->rawIndexData : nullptr;
				if (!indexList) {
					continue;
				}
				for (std::uint32_t t = 0; t < partition.triangles; ++t) {
					const std::uint16_t a = indexList[t * 3];
					const std::uint16_t b = indexList[t * 3 + 1];
					const std::uint16_t c = indexList[t * 3 + 2];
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
					if (!spans && a < result.dominant.size() && b < result.dominant.size() && c < result.dominant.size()) {
						spans = apart(result, options, result.dominant[a], result.dominant[b]) || apart(result, options, result.dominant[b], result.dominant[c]) ||
						        apart(result, options, result.dominant[a], result.dominant[c]);
					}
					result.dropped += spans ? 1 : 0;
					if (single) {
						result.indices.push_back(spans ? 0 : a);
						result.indices.push_back(spans ? 0 : b);
						result.indices.push_back(spans ? 0 : c);
					}
				}
			}
			auto& partition = skinPartition->partitions[0];
			auto* buffer = partition.buffData;
			if (!single || skinPartition->numPartitions != 1) {
				result.blocker = "partitions";
			} else if (result.geometryType != static_cast<std::uint32_t>(RE::BSGeometry::Type::kTriShape)) {
				result.blocker = "type";
			} else if (!buffer || !buffer->rawIndexData || !buffer->rawVertexData || !buffer->indexBuffer || !buffer->vertexBuffer ||
					   partition.triangles == 0 || result.vertices >= 0x10000) {
				result.blocker = "buffer";
			} else if (partition.strips != 0) {
				result.blocker = "strips";
			}
			result.swappable = !*result.blocker;
			if (!result.swappable) {
				result.indices.clear();
			}
			results.push_back(std::move(result));
		}
		return results;
	}

	bool applyToShape(RE::BSTriShape& shape, const ShapeResult& result, AppliedShape& record, std::vector<RE::NiPointer<RE::NiSkinPartition>>& retired)
	{
		if (!result.swappable) {
			return false;
		}
		auto* skin = shape.GetGeometryRuntimeData().skinInstance.get();
		if (!skin || !skin->skinPartition) {
			return false;
		}
		if (record.original && (record.shape.get() != &shape || record.skinInstance.get() != skin || skin->skinPartition.get() != record.current.get())) {
			return false;
		}
		const RE::NiSkinPartition* source = record.original ? record.original.get() : skin->skinPartition.get();
		if (!source || source->partitions.size() != 1 || source->vertexCount >= 0x10000) {
			return false;
		}
		const auto& sourcePartition = source->partitions[0];
		const auto* sourceBuffer = sourcePartition.buffData;
		if (sourcePartition.strips != 0 || sourcePartition.triangles == 0 || !sourceBuffer || !sourceBuffer->rawIndexData ||
			!sourceBuffer->rawVertexData || !sourceBuffer->indexBuffer || !sourceBuffer->vertexBuffer ||
			result.indices.size() != static_cast<std::size_t>(sourcePartition.triangles) * 3) {
			return false;
		}
		RE::NiPointer<RE::NiSkinPartition> copy = buildCopy(*source, result.indices, result.vertexData);
		if (!copy) {
			return false;
		}
		if (!record.original) {
			record.shape = RE::NiPointer<RE::BSTriShape>(&shape);
			record.skinInstance = RE::NiPointer<RE::NiSkinInstance>(skin);
			record.original = RE::NiPointer<RE::NiSkinPartition>(const_cast<RE::NiSkinPartition*>(source));
		}
		if (record.current) {
			retired.push_back(std::move(record.current));
		}
		record.current = copy;
		skin->skinPartition = std::move(copy);
		return true;
	}

	void restoreShape(AppliedShape& record, std::vector<RE::NiPointer<RE::NiSkinPartition>>& retired)
	{
		if (record.current) {
			retired.push_back(std::move(record.current));
		}
		if (record.shape && record.skinInstance && record.original) {
			auto* skin = record.shape->GetGeometryRuntimeData().skinInstance.get();
			if (skin == record.skinInstance.get()) {
				skin->skinPartition = record.original;
			}
		}
		record = {};
	}
}
