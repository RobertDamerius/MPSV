#pragma once


#include <mpsv/common/Common.hpp>
#include <mpsv/planner/OnlinePlannerInput.hpp>


namespace mpsv::planner {


/**
 * @brief This class represents the input to the asynchronous online planning algorithm (online sequential planner).
 */
class AsyncOnlinePlannerInput: public mpsv::planner::OnlinePlannerInput {
    public:
        bool enable{};   // True if the asynchronous online planner should be enabled, false if the planner should go into standby mode.
        bool reset{};    // True if the asynchronous online planner should be reset. A reset is ensured to be performed before the next internal solve operation of the planner.

        /**
         * @brief Clear the input and set default values.
         */
        void Clear() noexcept {
            mpsv::planner::OnlinePlannerInput::Clear();
            enable = false;
            reset = false;
        }

        /**
         * @brief Transfer this object's data to another object.
         * @param[in] dst The destination object to which to move the data of this object.
         * @details The base input's fields are transferred as documented there; enable and reset are copied.
         */
        void MoveTo(mpsv::planner::AsyncOnlinePlannerInput& dst) noexcept {
            mpsv::planner::OnlinePlannerInput::MoveTo(dst);
            dst.enable = enable;
            dst.reset = reset;
        }
};


} /* namespace: mpsv::planner */
