#pragma once


#include <mpsv/common/Common.hpp>
#include <mpsv/common/ErrorCode.hpp>


namespace mpsv::planner {


/**
 * @brief Constant-size output data for the asynchronous receding-horizon planner.
 */
struct AsyncRecedingHorizonPlannerOutput {
    double timestamp{};                                                                                                      // Monotonically increasing timestamp in seconds (arbitrary time origin defined by the user) indicating the initial time point of the trajectory.
    std::array<double, 3U> originLLA{};                                                                                      // Geographical origin to which this output belongs, given as {lat, lon, alt}.
    double sampletime{};                                                                                                     // Sample time of the trajectory data in seconds.
    std::array<std::array<double, 12U>, 500U> trajectory{};                                                                  // Resulting trajectory, where each element is given as {x, y, psi, u, v, r, X, Y, N, Xc, Yc, Nc}. The initial state and input is not inserted. The actual length of the trajectory is given by numTrajectoryPoints.
    std::int32_t numTrajectoryPoints{};                                                                                      // Number of points contained in the trajectory.
    std::uint8_t errorCode{static_cast<std::uint8_t>(mpsv::error_code::ASYNCRECEDINGHORIZONPLANNER_OUTPUT_NOT_AVAILABLE)};   // An error code indicating a planner error.
    std::uint8_t performedReset : 1 {};                                                                                      // True if a reset has been performed, false otherwise.
    std::uint8_t trajectoryTruncated : 1 {};                                                                                 // True if the trajectory was truncated to fit the output buffer.
    std::uint8_t : 6;                                                                                                        // Reserved. Set to zero.
    std::array<std::uint8_t, 2U> reserved{};                                                                                 // Reserved. Set to zero.
    struct PathPlanner {
        double timestampOfComputationUTC{};                                                                                  // Timestamp (seconds of the day, UTC) indicating the time at which the solution was computed.
        double cost{};                                                                                                       // Cost of the current solution: the total cost from the initial node to the final node of the path along the path.
        std::array<std::array<double, 3U>, 100U> path{};                                                                     // Resulting path of the internal path planning problem, where each pose is given as {x, y, psi}. The actual length of the path is given by numPoses.
        std::int32_t numPoses{};                                                                                             // Number of poses representing the path, i.e., the length of the path.
        std::uint32_t numberOfPerformedIterations{};                                                                         // Total number of iterations performed since the latest prepare step.
        std::uint8_t goalReached : 1 {};                                                                                     // True if the goal is reached, false otherwise. The goal is reached when the final pose of the path equals the desired final pose of the planning problem.
        std::uint8_t pathTruncated : 1 {};                                                                                   // True if the path was truncated to fit the output buffer.
        std::uint8_t : 6;                                                                                                    // Reserved. Set to zero.
        std::array<std::uint8_t, 7U> reserved{};                                                                             // Reserved. Set to zero.
    } pathPlanner{};                                                                                                         // Results from the path planner.
    struct MotionPlanner {
        double timestampOfComputationUTC{};                                                                                  // Timestamp (seconds of the day, UTC) indicating the time at which the solution was computed.
        double cost{};                                                                                                       // Cost of the current solution: the total cost from the initial node to the final node of the reference path along the reference path.
        std::array<std::array<double, 3U>, 100U> referencePath{};                                                            // Resulting reference path of the internal motion planning problem, where each pose is given as {x, y, psi}. The actual length of the reference path is given by numPoses.
        std::int32_t numPoses{};                                                                                             // Number of poses representing the reference path, i.e., the length of the reference path.
        std::uint32_t numberOfPerformedIterations{};                                                                         // Total number of iterations performed since the latest prepare step.
        std::uint8_t goalReached : 1 {};                                                                                     // True if the goal is reached, false otherwise. The goal is reached when the final pose of the reference path equals the desired final pose of the planning problem.
        std::uint8_t referencePathTruncated : 1 {};                                                                          // True if the reference path was truncated to fit the output buffer.
        std::uint8_t : 6;                                                                                                    // Reserved. Set to zero.
        std::array<std::uint8_t, 7U> reserved{};                                                                             // Reserved. Set to zero.
    } motionPlanner{};                                                                                                       // Results from the motion planner.
};

static_assert(std::is_standard_layout_v<AsyncRecedingHorizonPlannerOutput>);
static_assert(std::is_trivially_copyable_v<AsyncRecedingHorizonPlannerOutput>);
static_assert(sizeof(AsyncRecedingHorizonPlannerOutput) == 52912U);


} /* namespace: mpsv::planner */
