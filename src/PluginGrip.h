#pragma once

#include "PluginGripAPI.h"
#include "hdtSkinnedMesh/hdtSkinnedMeshSystem.h"

#include <array>
#include <vector>

namespace hdt
{
	class GripService final : public IGripService
	{
	public:
		static GripService& instance();

		std::uint32_t queryStrands(const Vec3& center, float radius, StrandSegment* out, std::uint32_t capacity) override;
		StrandHoldState beginHold(const StrandHold& hold) override;
		StrandHoldState updateHold(std::uint32_t handle, const Vec3& target) override;
		void endHold(std::uint32_t handle) override;
		StrandHoldState getHoldState(std::uint32_t handle) override;
		void endAllHolds() override;
		void clear();

		void update(float timeStep, const std::vector<RE::BSTSmartPointer<SkinnedMeshSystem>>& systems);

	private:
		static constexpr std::uint32_t kHandsMax = 2;
		static constexpr std::uint32_t kHoldsPerHand = 12;
		static constexpr std::uint32_t kSlots = kHandsMax * kHoldsPerHand;

		struct Hold
		{
			bool used = false;
			std::uint32_t serial = 0;
			StrandHold request;
			std::uint32_t missedSteps = 0;
			StrandHoldState state;
		};
		std::array<Hold, kSlots> m_holds;
		std::uint32_t m_serial = 0;

		Hold* find(std::uint32_t handle);
	};
}
