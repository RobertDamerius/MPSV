#pragma once


#include <cstdint>
#include <array>
#include <type_traits>
#include <mpsv_mpsv.hpp>


/**
 * @brief This structure defines the input data for the path planner wrapper class.
 */
struct __attribute__((packed)) serialization_path_planner_input {
    struct __attribute__((packed)) {
        struct __attribute__((packed)) {
            double resolution;                                              // Resolution (> 1.0e-3) of the grid map (dimension of one cell).
            double distanceScale;                                           // Scale factor (>= 0) for obstacle distance (d) cost in cost map: scale*exp(-decay*d^2).
            double distanceDecay;                                           // Decay factor (> 0) for obstacle distance (d) cost in cost map: scale*exp(-decay*d^2).
        } costMap;
        struct __attribute__((packed)) {
            double collisionCheckMaxPositionDeviation;                      // Maximum position deviation for path subdivision during collision checking. Must be at least 0.01 meters.
            double collisionCheckMaxAngleDeviation;                         // Maximum angle deviation for path subdivision during collision checking. Must be at least 1 degree.
            std::array<std::array<float, 2U>, 100U> verticesVehicleShape;   // Vertex data of the vehicle shape. Multiple convex polygons are separated by non-finite vertices.
            std::array<std::array<float, 2U>, 10U> skeletalPoints;          // Skeletal points (b-frame) at which the cost map is to be evaluated. Non-finite entries are ignored.
        } geometry;
        struct __attribute__((packed)) {
            double weightPsi;                                               // Weighting for yaw angle in distance metric function.
            double weightSway;                                              // Weighting for sway movement (heading angle with respect to perpendicular direction of movement).
            double weightReverseScale;                                      // Weighting for sway and reverse movement (heading angle with respect to line angle).
            double weightReverseDecay;                                      // Decay factor (> 0) for the weighting function that weights sway and reverse movement.
        } metric;
        struct __attribute__((packed)) {
            std::uint32_t periodGoalSampling;                               // Iteration period for goal sampling. Specifies how often the goal value should be used for sampling.
            double maxComputationTime;                                      // The maximum computation time in seconds allowed before leaving the iteration loop.
        } pathPlanner;
    } parameter;
    std::array<double, 3U> initialPose;                                     // Initial pose given as {x,y,psi}.
    std::array<double, 3U> finalPose;                                       // Final pose given as {x,y,psi}.
    std::array<double, 2U> originOldToNew;                                  // Translation between two consecutive problems. If the origin of the previous problem is different to the origin of the new problem, then the tree must be transformed during a warm start. This vector specifies the position of the new origin with respect to the old origin (vector from old origin to new origin).
    std::array<double, 3U> samplingBoxCenterPose;                           // Center pose of the sampling box given as {x,y,psi}. The angle indicates the orientation of the box.
    std::array<double, 2U> samplingBoxDimension;                            // Positive dimensions (> 0) of the sampling box along major and minor axes.
    std::array<std::array<float, 2U>, 8000U> verticesStaticObstacles;       // Vertex data of the static obstacles. Multiple convex polygons are separated by non-finite vertices.
};


/**
 * @brief This structure defines the output data for the path planner wrapper class.
 */
struct __attribute__((packed)) serialization_path_planner_output {
    std::uint8_t errorCode;                           // Non-zero error code value if input or parameter data is invalid.
    std::uint8_t goalReached:1;                       // True if goal is reached, false otherwise. The goal is reached, if the final pose of the path is equal to the desired final pose of the path planning problem.
    std::uint8_t pathTruncated:1;                     // True if the path was truncated to fit the output buffer.
    std::uint8_t reserved:6;                          // Reserved bits, unused, set to zero.
    std::uint32_t numberOfPerformedIterations;        // The total number of iterations that have been performed since the latest prepare step.
    double timestampOfComputationUTC;                 // Timestamp that indicates the time (seconds of the day, UTC) when the solution was computed.
    double cost;                                      // The cost of the current solution, given as the total cost from the initial node to the final node of the path along the path.
    std::int32_t numPoses;                            // Number of poses included in the output path.
    std::array<std::array<double, 3U>, 1000U> path;   // Resulting path, where each pose is given as {x,y,psi}. The first element always corresponds to the initial pose. If the goal is reached and pathTruncated is false, the final pose corresponds to the desired final pose of the path planning problem.
};


/**
 * @brief This class represents a wrapper for the path planner. It uses a custom IO data structure that is used to exchange data to simulink.
 */
class MPSV_WrapperPathPlanner {
        /* strctures must be an implicit-lifetime type (trivially copyable structs qualify) */
        static_assert(std::is_trivially_copyable_v<serialization_path_planner_input>);
        static_assert(std::is_trivially_copyable_v<serialization_path_planner_output>);

    public:
        /**
         * @brief Destroy the wrapper object.
         * @details Calls the @ref Terminate member function.
         */
        ~MPSV_WrapperPathPlanner() {
            Terminate();
        }

        /**
         * @brief Initialize the wrapper. The memory for the internal path planner is allocated.
         * @param[in] maxNumNodes Maximum number of nodes to be used in the tree. A fixed-node RRT* planner is used. If the tree contains the maximum number of nodes, random leaf nodes are removed. If all nodes belong to the solution and can't be removed, then the outOfNodes error is set in the output.
         * @param[in] maxNumSamples Maximum number of random samples to be generated in advance. A circular buffer of random samples is generated for fast sampling. The buffer can be quite large to ensure, that no duplicated samples are drawn within one solve operation.
         * @param[in] maxNumCells Maximum number of cells in the cost map.
         */
        void Initialize(std::int16_t maxNumNodes, std::uint32_t maxNumSamples, std::uint32_t maxNumCells);

        /**
         * @brief Terminate the wrapper. Internal planner memory is released when the wrapper is destroyed.
         */
        void Terminate();

        /**
         * @brief Perform one step of the wrapper. The parameters are applied to the internal path planner and the problem is solved using the input data.
         * @param[out] output Output where to store the results of the solved path planning problem.
         * @param[in] input Input data defining the path planning problem to be solved.
         */
        void Step(serialization_path_planner_output* const output, const serialization_path_planner_input* const input) noexcept;

    protected:
        mpsv::planner::PathPlanner m_pathPlanner;                        // The internal path planner.
        mpsv::planner::PathPlannerInput m_pathPlannerInput;              // The input data to the path planner.
        mpsv::planner::PathPlannerOutput m_pathPlannerOutput;            // The output data from the path planner.
        mpsv::planner::PathPlannerParameterSet m_pathPlannerParameter;   // The parameter set for the path planner.

        /**
         * @brief Deserialize the input data to the internal path planner data.
         * @param[in] input Input data to be deserialized.
         */
        void DeserializeInput(const serialization_path_planner_input* const input) noexcept;

        /**
         * @brief Serialize the output data from the internal path planner data.
         * @param[out] output Output where to store the serialized results.
         */
        void SerializeOutput(serialization_path_planner_output* const output) noexcept;
};
