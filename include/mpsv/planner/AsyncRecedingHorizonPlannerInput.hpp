#pragma once


#include <mpsv/common/Common.hpp>
#include <mpsv/planner/RecedingHorizonPlannerInput.hpp>


namespace mpsv::planner {


/**
 * @brief This class represents the input to the asynchronous receding-horizon planning algorithm (receding-horizon sequential planner).
 */
class AsyncRecedingHorizonPlannerInput: public mpsv::planner::RecedingHorizonPlannerInput {
    public:
        bool enable{};   // True if the asynchronous receding-horizon planner should be enabled, false if the planner should go into standby mode.
        bool reset{};    // True if the asynchronous receding-horizon planner should be reset. A reset is ensured to be performed before the next internal solve operation of the planner.

        /**
         * @brief Clear the input and set default values.
         */
        void Clear() noexcept {
            mpsv::planner::RecedingHorizonPlannerInput::Clear();
            enable = false;
            reset = false;
        }

        /**
         * @brief Transfer this object's data to another object.
         * @param[in] dst The destination object to which to move the data of this object.
         * @details The base input's fields are transferred as documented there; enable and reset are copied.
         */
        void MoveTo(mpsv::planner::AsyncRecedingHorizonPlannerInput& dst) noexcept {
            mpsv::planner::RecedingHorizonPlannerInput::MoveTo(dst);
            dst.enable = enable;
            dst.reset = reset;
        }
};


} /* namespace: mpsv::planner */
