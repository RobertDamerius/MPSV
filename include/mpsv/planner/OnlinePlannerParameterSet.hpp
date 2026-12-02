#pragma once


#include <mpsv/common/Common.hpp>
#include <mpsv/planner/SequentialPlannerParameterSet.hpp>
#include <mpsv/planner/ParameterTypes.hpp>
#include <mpsv/logging/File.hpp>
#include <mpsv/common/ErrorCode.hpp>


namespace mpsv::planner {


/**
 * @brief This class represents the parameter set for the online planning algorithm (online sequential planner).
 */
class OnlinePlannerParameterSet {
    public:
        mpsv::planner::SequentialPlannerParameterSet sequentialPlanner;   // Parameters for the sequential planner.
        mpsv::planner::ParameterOnlinePlanner onlinePlanner;              // Parameters for the online planner.

        /**
         * @brief Clear the sequential planner parameter object and set default values.
         */
        void Clear() noexcept {
            sequentialPlanner.Clear();
            onlinePlanner.Clear();
        }

        /**
         * @brief Check whether this parameter set is valid or not.
         * @return mpsv::error_code::NONE if all attributes are valid, a non-zero error code otherwise.
         */
        [[nodiscard]] error_code IsValid() const noexcept {
            error_code e;
            if (error_code::NONE != (e = sequentialPlanner.IsValid())) {
                return e;
            }
            if (error_code::NONE != (e = onlinePlanner.IsValid())) {
                return e;
            }
            double numStepsOnReset{(onlinePlanner.maxComputationTimeMotionOnReset + onlinePlanner.maxComputationTimePathOnReset + onlinePlanner.additionalAheadPlanningTime) / sequentialPlanner.motionPlanner.sampletime};
            if (!std::isfinite(numStepsOnReset) || (numStepsOnReset >= 0x0000FFFFU)) {
                return error_code::PARAM_ONLINEPLANNER_NUM_SIMULATION_STEPS;
            }
            double numSteps{(onlinePlanner.maxComputationTimeMotion + onlinePlanner.maxComputationTimePath + onlinePlanner.additionalAheadPlanningTime) / sequentialPlanner.motionPlanner.sampletime};
            if (!std::isfinite(numSteps) || (numSteps >= 0x0000FFFFU)) {
                return error_code::PARAM_ONLINEPLANNER_NUM_SIMULATION_STEPS;
            }
            return error_code::NONE;
        }

        /**
         * @brief Transfer this object's data to another object.
         * @param[in] dst The destination object to which to move the data of this object.
         * @details Parameter values are copied, while skeletal points and vehicle shapes are swapped. This object remains valid, but those containers become the destination's previous containers.
         */
        void MoveTo(mpsv::planner::OnlinePlannerParameterSet& dst) noexcept {
            dst.sequentialPlanner.costMap = sequentialPlanner.costMap;
            dst.sequentialPlanner.geometry.collisionCheckMaxPositionDeviation = sequentialPlanner.geometry.collisionCheckMaxPositionDeviation;
            dst.sequentialPlanner.geometry.collisionCheckMaxAngleDeviation = sequentialPlanner.geometry.collisionCheckMaxAngleDeviation;
            dst.sequentialPlanner.geometry.skeletalPoints.swap(sequentialPlanner.geometry.skeletalPoints);
            dst.sequentialPlanner.geometry.vehicleShape.Swap(sequentialPlanner.geometry.vehicleShape);
            dst.sequentialPlanner.metric = sequentialPlanner.metric;
            dst.sequentialPlanner.model = sequentialPlanner.model;
            dst.sequentialPlanner.motionPlanner = sequentialPlanner.motionPlanner;
            dst.sequentialPlanner.pathPlanner = sequentialPlanner.pathPlanner;
            dst.onlinePlanner.maxComputationTimePathOnReset = onlinePlanner.maxComputationTimePathOnReset;
            dst.onlinePlanner.maxComputationTimeMotionOnReset = onlinePlanner.maxComputationTimeMotionOnReset;
            dst.onlinePlanner.maxComputationTimePath = onlinePlanner.maxComputationTimePath;
            dst.onlinePlanner.maxComputationTimeMotion = onlinePlanner.maxComputationTimeMotion;
            dst.onlinePlanner.additionalAheadPlanningTime = onlinePlanner.additionalAheadPlanningTime;
            dst.onlinePlanner.additionalTrajectoryDuration = onlinePlanner.additionalTrajectoryDuration;
            dst.onlinePlanner.timeKeepPastTrajectory = onlinePlanner.timeKeepPastTrajectory;
        }

        /**
         * @brief Write the whole parameter set to the log file.
         * @param[in] file The log file to which to write the data to.
         * @param[in] preString A pre-string to be inserted at the beginning of variable names.
         */
        void WriteToFile(mpsv::logging::File& file, std::string preString) noexcept {
            sequentialPlanner.WriteToFile(file, preString + "sequentialPlanner.");
            onlinePlanner.WriteToFile(file, preString + "onlinePlanner.");
        }
};


} /* namespace: mpsv::planner */
