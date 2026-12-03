#pragma once


#include <mpsv/common/Common.hpp>
#include <mpsv/planner/SequentialPlannerParameterSet.hpp>
#include <mpsv/planner/ParameterTypes.hpp>
#include <mpsv/logging/File.hpp>
#include <mpsv/common/ErrorCode.hpp>


namespace mpsv::planner {


/**
 * @brief This class represents the parameter set for the receding-horizon planning algorithm (receding-horizon sequential planner).
 */
class RecedingHorizonPlannerParameterSet {
    public:
        mpsv::planner::SequentialPlannerParameterSet sequentialPlanner;   // Parameters for the sequential planner.
        mpsv::planner::ParameterRecedingHorizonPlanner recedingHorizonPlanner; // Parameters for the receding-horizon planner.

        /**
         * @brief Clear the sequential planner parameter object and set default values.
         */
        void Clear() noexcept {
            sequentialPlanner.Clear();
            recedingHorizonPlanner.Clear();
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
            if (error_code::NONE != (e = recedingHorizonPlanner.IsValid())) {
                return e;
            }
            double numStepsOnReset{(recedingHorizonPlanner.maxComputationTimeMotionOnReset + recedingHorizonPlanner.maxComputationTimePathOnReset + recedingHorizonPlanner.additionalAheadPlanningTime) / sequentialPlanner.motionPlanner.sampletime};
            if (!std::isfinite(numStepsOnReset) || (numStepsOnReset >= 0x0000FFFFU)) {
                return error_code::PARAM_RECEDINGHORIZONPLANNER_NUM_SIMULATION_STEPS;
            }
            double numSteps{(recedingHorizonPlanner.maxComputationTimeMotion + recedingHorizonPlanner.maxComputationTimePath + recedingHorizonPlanner.additionalAheadPlanningTime) / sequentialPlanner.motionPlanner.sampletime};
            if (!std::isfinite(numSteps) || (numSteps >= 0x0000FFFFU)) {
                return error_code::PARAM_RECEDINGHORIZONPLANNER_NUM_SIMULATION_STEPS;
            }
            return error_code::NONE;
        }

        /**
         * @brief Transfer this object's data to another object.
         * @param[in] dst The destination object to which to move the data of this object.
         * @details Parameter values are copied, while skeletal points and vehicle shapes are swapped. This object remains valid, but those containers become the destination's previous containers.
         */
        void MoveTo(mpsv::planner::RecedingHorizonPlannerParameterSet& dst) noexcept {
            dst.sequentialPlanner.costMap = sequentialPlanner.costMap;
            dst.sequentialPlanner.geometry.collisionCheckMaxPositionDeviation = sequentialPlanner.geometry.collisionCheckMaxPositionDeviation;
            dst.sequentialPlanner.geometry.collisionCheckMaxAngleDeviation = sequentialPlanner.geometry.collisionCheckMaxAngleDeviation;
            dst.sequentialPlanner.geometry.skeletalPoints.swap(sequentialPlanner.geometry.skeletalPoints);
            dst.sequentialPlanner.geometry.vehicleShape.Swap(sequentialPlanner.geometry.vehicleShape);
            dst.sequentialPlanner.metric = sequentialPlanner.metric;
            dst.sequentialPlanner.model = sequentialPlanner.model;
            dst.sequentialPlanner.motionPlanner = sequentialPlanner.motionPlanner;
            dst.sequentialPlanner.pathPlanner = sequentialPlanner.pathPlanner;
            dst.recedingHorizonPlanner.maxComputationTimePathOnReset = recedingHorizonPlanner.maxComputationTimePathOnReset;
            dst.recedingHorizonPlanner.maxComputationTimeMotionOnReset = recedingHorizonPlanner.maxComputationTimeMotionOnReset;
            dst.recedingHorizonPlanner.maxComputationTimePath = recedingHorizonPlanner.maxComputationTimePath;
            dst.recedingHorizonPlanner.maxComputationTimeMotion = recedingHorizonPlanner.maxComputationTimeMotion;
            dst.recedingHorizonPlanner.additionalAheadPlanningTime = recedingHorizonPlanner.additionalAheadPlanningTime;
            dst.recedingHorizonPlanner.additionalTrajectoryDuration = recedingHorizonPlanner.additionalTrajectoryDuration;
            dst.recedingHorizonPlanner.timeKeepPastTrajectory = recedingHorizonPlanner.timeKeepPastTrajectory;
        }

        /**
         * @brief Write the whole parameter set to the log file.
         * @param[in] file The log file to which to write the data to.
         * @param[in] preString A pre-string to be inserted at the beginning of variable names.
         */
        void WriteToFile(mpsv::logging::File& file, std::string preString) noexcept {
            sequentialPlanner.WriteToFile(file, preString + "sequentialPlanner.");
            recedingHorizonPlanner.WriteToFile(file, preString + "recedingHorizonPlanner.");
        }
};


} /* namespace: mpsv::planner */
