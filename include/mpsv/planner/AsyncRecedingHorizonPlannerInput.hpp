#pragma once


#include <mpsv/common/Common.hpp>


namespace mpsv::planner {


/**
 * @brief Constant-size input data for the asynchronous receding-horizon planner containing real-time data and parameters.
 */
struct AsyncRecedingHorizonPlannerInput {
    double timestamp{};                                                            // Monotonically increasing timestamp in seconds (arbitrary time origin defined by the user) indicating the initial time point corresponding to initialStateAndInput.
    std::array<double, 3U> originLLA{};                                            // Geographical origin to which this input belongs, given as {lat, lon, alt}.
    std::array<double, 12U> initialStateAndInput{};                                // Initial state and input, given as {x, y, psi, u, v, r, X, Y, N, Xc, Yc, Nc}.
    std::array<double, 3U> finalPose{};                                            // Final pose, given as {x, y, psi}.
    std::array<double, 3U> samplingBoxCenterPose{};                                // Center pose of the sampling box, given as {x, y, psi}. The angle specifies the orientation of the box.
    std::array<double, 2U> samplingBoxDimension{};                                 // Positive dimensions (> 0) of the sampling box along its major and minor axes.
    std::array<std::array<double, 2U>, 8000U> verticesStaticObstacles{};           // Vertex data of the static obstacles. Multiple convex polygons are separated by non-finite vertices.
    std::uint8_t reset : 1 {};                                                     // True if the asynchronous receding-horizon planner should be reset. The reset is guaranteed to be performed before the next internal solve operation of the planner.
    std::uint8_t : 7;                                                              // Reserved. Set to zero.
    std::array<std::uint8_t, 7U> reserved{};                                       // Reserved. Set to zero.
    struct Parameter {
        struct SequentialPlanner {
            struct Geometry {
                double collisionCheckMaxPositionDeviation{};                       // Maximum position deviation for path subdivision during collision checking. Must be at least 0.01 m.
                double collisionCheckMaxAngleDeviation{};                          // Maximum angle deviation for path subdivision during collision checking. Must be at least 1 degree.
                std::array<std::array<double, 2U>, 100U> verticesVehicleShape{};   // Vertex data of the vehicle shape. Multiple convex polygons are separated by non-finite vertices.
                std::array<std::array<double, 2U>, 10U> skeletalPoints{};          // Skeletal points (body frame) at which the cost map is evaluated. Non-finite entries are ignored.
            } geometry;                                                            // Geometry parameters of the sequential planner.
            struct CostMap {
                double resolution{};                                               // Resolution of the grid map (dimension of one cell). Must be greater than 1.0e-3.
                double distanceScale{};                                            // Scale factor (>= 0) for the obstacle distance cost in the cost map, applied as scale*exp(-decay*d^2), where d is the distance to the obstacle.
                double distanceDecay{};                                            // Decay factor (> 0) for the obstacle distance cost in the cost map, applied as scale*exp(-decay*d^2).
            } costMap;                                                             // Cost map parameters of the sequential planner.
            struct Metric {
                double weightPsi{};                                                // Weighting of the heading angle (psi) in the distance metric.
                double weightSway{};                                               // Weighting of the sway movement (heading angle with respect to the direction perpendicular to the direction of movement).
                double weightReverseScale{};                                       // Weighting of the sway and reverse movement (heading angle with respect to the line angle).
                double weightReverseDecay{};                                       // Decay factor (> 0) of the weighting function that weights the sway and reverse movement.
            } metric;                                                              // Metric parameters of the sequential planner.
            struct Model {
                std::array<double, 36U> matF{};                                    // 3-by-12 coefficient matrix (row-major order) of the model nu_dot = F*n(nu) + B*tau.
                std::array<double, 9U> matB{};                                     // 3-by-3 input matrix (row-major order) of the model nu_dot = F*n(nu) + B*tau.
                std::array<double, 3U> vecTimeconstantsXYN{};                      // Time constants {TX, TY, TN} for the input force dynamics.
                std::array<double, 3U> vecTimeconstantsInput{};                    // Time constants {Tf1, Tf2, Tf3} for the input filter dynamics.
                std::array<double, 3U> lowerLimitXYN{};                            // Lower saturation values for the input vector u of the model nu_dot = F*n(nu) + B*tau.
                std::array<double, 3U> upperLimitXYN{};                            // Upper saturation values for the input vector u of the model nu_dot = F*n(nu) + B*tau.
            } model;                                                               // Model parameters of the sequential planner.
            struct PathPlanner {
                std::uint32_t periodGoalSampling{};                                // Iteration period for goal sampling; specifies how often the goal is used for sampling.
                std::array<std::uint8_t, 4U> reserved{};                           // Reserved. Set to zero.
            } pathPlanner;                                                         // Path planner parameters of the sequential planner.
            struct MotionPlanner {
                double samplingRangePosition{};                                    // Range in meters for sampling the position around a given path.
                double samplingRangeAngle{};                                       // Range in radians for sampling the angle around a given path.
                double sampletime{};                                               // Sample time used for the fixed-step trajectory simulation.
                double maxInputPathLength{};                                       // Maximum length (> 0) of the input path (x, y only). The input path is trimmed to this maximum length; the trimmed pose may be interpolated.
                std::uint32_t periodGoalSampling{};                                // Iteration period for goal sampling; specifies how often the goal is used for sampling.
                std::array<std::uint8_t, 4U> reserved{};                           // Reserved. Set to zero.
                struct Controller {
                    double maxRadiusX{};                                           // Maximum look-ahead distance for the longitudinal distance during pose control.
                    double maxRadiusY{};                                           // Maximum look-ahead distance for the lateral distance during pose control.
                    double maxRadiusPsi{};                                         // Maximum look-ahead distance for the angular distance during pose control.
                    double minRadiusPosition{};                                    // Minimum look-ahead distance for the position during pose control. The guidance law limits the radius according to nearby obstacles, but it never falls below this value.
                    std::array<double, 36U> matK{};                                // 3-by-12 control gain matrix (row-major order) for pose control.
                } controller;                                                      // Controller parameters of the motion planner.
                struct RegionOfAttraction {
                    std::array<double, 3U> rangePose{};                            // Pose box constraints of the region of attraction.
                    std::array<double, 3U> rangeUVR{};                             // Velocity box constraints of the region of attraction.
                    std::array<double, 3U> rangeXYN{};                             // Force range {dX, dY, dN}. A given force must lie in the range {[-dX, dX], [-dY, dY], [-dN, dN]} to be inside the region of attraction.
                } regionOfAttraction;                                              // Region of attraction parameters of the motion planner.
            } motionPlanner;                                                       // Motion planner parameters of the sequential planner.
        } sequentialPlanner;                                                       // Parameters of the sequential planner.
        struct RecedingHorizonPlanner {
            double maxComputationTimePathOnReset{};                                // Maximum computation time in seconds for path planning after a reset.
            double maxComputationTimeMotionOnReset{};                              // Maximum computation time in seconds for motion planning after a reset.
            double maxComputationTimePath{};                                       // Maximum computation time in seconds for path planning.
            double maxComputationTimeMotion{};                                     // Maximum computation time in seconds for motion planning.
            double additionalAheadPlanningTime{};                                  // Additional time in seconds added to the estimated computation time to obtain the future time point from which the next planning problem is started. Must be greater than zero.
            double additionalTrajectoryDuration{};                                 // Additional time added to the ahead planning time (= execution time + additional ahead planning time) to obtain the minimum time duration of a trajectory. Must be greater than zero.
            double timeKeepPastTrajectory{};                                       // Time in seconds to keep from a past trajectory. The past data of the previous trajectory is inserted at the beginning of a new solution. Inserting past data helps to handle imperfect time synchronization between the trajectory generator and the user of the trajectory data.
        } recedingHorizonPlanner;                                                  // Parameters of the receding-horizon planner.
    } parameter;                                                                   // Parameters for the sequential planner and the receding-horizon planner.
};

static_assert(std::is_standard_layout_v<AsyncRecedingHorizonPlannerInput>);
static_assert(std::is_trivially_copyable_v<AsyncRecedingHorizonPlannerInput>);
static_assert(sizeof(AsyncRecedingHorizonPlannerInput) == 130984U);


} /* namespace: mpsv::planner */
