#pragma once

#include "PluginMeshSeparation.h"
#include "PluginSystemAPI.h"
#include "hdtSkinnedMesh/hdtStiffSpringConstraint.h"
#include "hdtSkyrimSystem.h"

#include <memory>
#include <string>
#include <vector>

namespace hdt
{
	class ExternalClaim;
	class PluginSystem;

	PluginSystem* createPluginSystem(RE::NiNode* root, const SystemOptions& options);

	class PluginSystem final : public IPluginSystem
	{
	public:
		PluginSystem(RE::NiPointer<RE::NiNode> root, std::string physicsFile, bool offerToOwners, std::uint64_t gripFlags);

		void destroy() override;
		void setSimulated(bool simulated) override;
		bool reoffer() override;
		bool isOwned() const override { return m_claim != nullptr; }

		bool build();

		std::uint32_t boneCount() const override;
		const char* boneName(std::uint32_t index) const override;
		std::int32_t findBone(const char* name) const override;
		RE::NiNode* boneNode(std::uint32_t index) const override;
		void getBoneTransform(std::uint32_t index, RE::NiTransform& out) const override;
		float getBoneScale(std::uint32_t index) const override;

		void pinBone(std::uint32_t index) override;
		void pinBoneToNode(std::uint32_t index, RE::NiAVObject* anchor) override;
		void unpinBone(std::uint32_t index) override;
		bool isBonePinned(std::uint32_t index) const override;
		bool isBoneKinematic(std::uint32_t index) const override;

		bool getBodyState(std::uint32_t index, BodyState& out) const override;
		void setBodyState(std::uint32_t index, const BodyState& state) override;
		float getInverseMass(std::uint32_t index) const override;
		void setMassScale(std::uint32_t index, float scale) override;
		void applyCentralImpulse(std::uint32_t index, const Vec3& impulse) override;
		void applyForceField(const ForceField& field) override;
		void setWorldContactEnabled(std::uint32_t index, bool enabled) override;
		void applyCentralForce(std::uint32_t index, const Vec3& force) override;
		void setAngularFactor(std::uint32_t index, const Vec3& factor) override;

		bool getWindVelocity(std::uint32_t index, Vec3& out) const override;
		void setWindFactor(std::uint32_t index, float factor) override;
		bool getWindForce(std::uint32_t index, Vec3& out) const override;

		std::uint32_t springCount() const override { return static_cast<std::uint32_t>(m_springs.size()); }
		bool getSpring(std::uint32_t index, SpringInfo& out) const override;
		void setSpringOptions(std::uint32_t index, const SpringOptions& options) override;
		void breakSpring(std::uint32_t index) override;
		bool isSpringBroken(std::uint32_t index) const override;
		void setMeshSeparation(const MeshSeparationOptions& options) override;
		MeshSeparationState getMeshSeparationState() const override { return m_separationState; }
		const MeshSeparationOptions& separationOptions() const { return m_separationOptions; }

		std::vector<meshsep::ShapeResult> analyzeSeparation(const meshsep::Options& options) const;
		void updateSeparation();

	private:
		struct RetiredEntry
		{
			RE::NiPointer<RE::NiSkinPartition> partition;
			std::int32_t framesRemaining = 4;
		};

		~PluginSystem() = default;

		SkyrimBone* bone(std::uint32_t index) const;
		std::int32_t indexOf(const SkinnedMeshBone* bone) const;
		void teardown();
		void restoreSeparation();
		void retire(std::vector<RE::NiPointer<RE::NiSkinPartition>>& partitions);

		RE::BSTSmartPointer<SkyrimSystem> m_system;
		std::shared_ptr<ExternalClaim> m_claim;
		RE::NiPointer<RE::NiNode> m_root;
		std::string m_physicsFile;
		bool m_offerToOwners;
		std::uint64_t m_gripFlags;
		bool m_simulated = false;
		std::vector<StiffSpringConstraint*> m_springs;
		std::vector<std::uint8_t> m_pinned;
		std::vector<float> m_massScale;
		MeshSeparationOptions m_separationOptions;
		bool m_separationDirty = false;
		MeshSeparationState m_separationState = MeshSeparationState::None;
		std::vector<meshsep::AppliedShape> m_separated;
		std::vector<RetiredEntry> m_retired;
	};
}
