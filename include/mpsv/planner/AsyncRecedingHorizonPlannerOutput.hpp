#pragma once


#include <mpsv/common/Common.hpp>
#include <mpsv/planner/RecedingHorizonPlannerOutput.hpp>
#include <mpsv/runtime/WorkerThread.hpp>
#include <mpsv/common/ErrorCode.hpp>


namespace mpsv::planner {


/**
 * @brief This class represents the output to the asynchronous receding-horizon planning algorithm (receding-horizon sequential planner).
 */
class AsyncRecedingHorizonPlannerOutput: public mpsv::planner::RecedingHorizonPlannerOutput {
    public:
        mpsv::runtime::WorkerThreadState threadState{mpsv::runtime::WorkerThreadState::offline};   // The state of the planning thread.

        /**
         * @brief Clear the output and set default values.
         */
        void Clear() noexcept {
            mpsv::planner::RecedingHorizonPlannerOutput::Clear();
            threadState = mpsv::runtime::WorkerThreadState::offline;
        }

        /**
         * @brief Transfer this object's data to another object.
         * @param[in] dst The destination object to which to move the data of this object.
         * @details The base output's data is transferred as documented there; threadState is copied.
         */
        void MoveTo(mpsv::planner::AsyncRecedingHorizonPlannerOutput& dst) noexcept {
            mpsv::planner::RecedingHorizonPlannerOutput::MoveTo(dst);
            dst.threadState = threadState;
        }
};


} /* namespace: mpsv::planner */
