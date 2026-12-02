#pragma once


#include <mpsv/common/Common.hpp>
#include <mpsv/logging/File.hpp>
#include <mpsv/common/ErrorCode.hpp>


namespace mpsv::planner {


/**
 * @brief This class represents the output of the motion planning algorithm.
 */
class MotionPlannerOutput {
    public:
        bool goalReached{};                                    // True if goal is reached, false otherwise. The goal is reached, if the final pose of the path is equal to the desired final pose of the path planning problem.
        mpsv::error_code errorCode{mpsv::error_code::NONE};    // Error code indicating the status of the motion planning operation.
        std::uint32_t numberOfPerformedIterations{};           // The total number of iterations that have been performed since the latest prepare step.
        double timestampOfComputationUTC{};                    // Timestamp that indicates the time (seconds of the day, UTC) when the solution was computed.
        double cost{};                                         // The cost of the current solution, given as the total cost from the initial node to the final node of the path along the path.
        std::vector<std::array<double, 3U>> referencePath{};   // Reference path that has been used as basis for trajectory generation. Each pose is given as {x,y,psi}. The first element always corresponds to the initial pose. If the goal is reached, then the final pose corresponds to the desired final pose of the planning problem.
        std::vector<std::array<double, 12U>> trajectory{};     // Resulting trajectory, where each element is given as {x,y,psi,u,v,r,X,Y,N,Xc,Yc,Nc}. The initial state and input is not inserted.
        double sampletime{};                                   // The sampletime of the trajectory in seconds.

        /**
         * @brief Clear the output and set default values.
         */
        void Clear() noexcept {
            errorCode = mpsv::error_code::NONE;
            goalReached = false;
            numberOfPerformedIterations = 0U;
            timestampOfComputationUTC = cost = 0.0;
            referencePath.clear();
            trajectory.clear();
            sampletime = 0.0;
        }

        /**
         * @brief Transfer this object's data to another object.
         * @param[in] dst The destination object to which to move the data of this object.
         * @details Scalar fields are copied and the path and trajectory vectors are swapped. This object remains valid, but its vectors become the destination's previous vectors.
         */
        void MoveTo(mpsv::planner::MotionPlannerOutput& dst) noexcept {
            dst.goalReached = goalReached;
            dst.errorCode = errorCode;
            dst.numberOfPerformedIterations = numberOfPerformedIterations;
            dst.timestampOfComputationUTC = timestampOfComputationUTC;
            dst.cost = cost;
            dst.referencePath.swap(referencePath);
            dst.trajectory.swap(trajectory);
            dst.sampletime = sampletime;
        }

        /**
         * @brief Write data to the log file.
         * @param[in] file The log file to which to write the data to.
         * @param[in] preString A pre-string to be inserted at the beginning of variable names.
         */
        void WriteToFile(mpsv::logging::File& file, std::string preString) noexcept {
            file.WriteField("bool", preString + "goalReached", {1U}, &goalReached, sizeof(goalReached));
            file.WriteField("uint8_t", preString + "errorCode", {1U}, &errorCode, sizeof(errorCode));
            file.WriteField("uint32_t", preString + "numberOfPerformedIterations", {1U}, &numberOfPerformedIterations, sizeof(numberOfPerformedIterations));
            file.WriteField("double", preString + "timestampOfComputationUTC", {1U}, &timestampOfComputationUTC, sizeof(timestampOfComputationUTC));
            file.WriteField("double", preString + "cost", {1U}, &cost, sizeof(cost));
            file.WriteVectorField(preString + "referencePath", referencePath);
            file.WriteVectorField(preString + "trajectory", trajectory);
            file.WriteField("double", preString + "sampletime", {1U}, &sampletime, sizeof(sampletime));
        }
};


} /* namespace: mpsv::planner */
