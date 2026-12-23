#pragma once


#include <mpsv/common/Common.hpp>
#include <mpsv/planner/RecedingHorizonPlanner.hpp>
#include <mpsv/planner/RecedingHorizonPlannerInput.hpp>
#include <mpsv/planner/RecedingHorizonPlannerOutput.hpp>
#include <mpsv/planner/RecedingHorizonPlannerParameterSet.hpp>
#include <mpsv/planner/AsyncRecedingHorizonPlannerInput.hpp>
#include <mpsv/planner/AsyncRecedingHorizonPlannerOutput.hpp>
#include <mpsv/runtime/TripleBuffer.hpp>


namespace mpsv::planner {


/**
 * @brief This class runs the receding-horizon planner in a separate thread and continuously solves sequential planning problems (path + motion planning).
 * It solves motion planning problems for a future timepoint and seamlessly merges the solution trajectory with the previous solution.
 */
class AsyncRecedingHorizonPlanner {
        static_assert(std::atomic<std::uint64_t>::is_always_lock_free, "64-bit atomics must be lock-free");
        using Input = mpsv::planner::AsyncRecedingHorizonPlannerInput;
        using Output = mpsv::planner::AsyncRecedingHorizonPlannerOutput;

    public:
        /**
         * @brief Construct a new asynchronous receding-horizon planner object.
         * @param[in] pathMaxNumNodes Maximum number of nodes to be used in the tree (path planner).
         * @param[in] pathMaxNumSamples Maximum number of random samples to be generated in advance (path planner).
         * @param[in] motionMaxNumNodes Maximum number of nodes to be used in the tree (motion planner).
         * @param[in] motionMaxNumSamples Maximum number of random samples to be generated in advance (motion planner).
         * @param[in] maxNumCells Maximum number of cells to be used in the cost map.
         * @param[in] ompNumThreads The number of threads to be used for parallel computing (OMP_NUM_THREADS). This value is only set if it's greater than zero!
         * @param[in] ompDynamic Greater than zero if dynamic adjustment of the number of threads should be enabled for parallel computing or zero to disable dynamic adjustment (OMP_DYNAMIC). If this value is set less than 0, this parameter is ignored.
         * @param[in] cpuCoreIDs The CPU core IDs to which the worker thread is pinned (linux-only). If the list is empty, the worker thread is not pinned to any CPU core. If the list contains invalid CPU core IDs, they are ignored.
         */
        AsyncRecedingHorizonPlanner(std::int16_t pathMaxNumNodes, std::uint32_t pathMaxNumSamples, std::int16_t motionMaxNumNodes, std::uint32_t motionMaxNumSamples, std::uint32_t maxNumCells, std::int32_t ompNumThreads, std::int32_t ompDynamic, std::vector<std::int32_t> cpuCoreIDs) noexcept {
            m_planner.Reconfigure(pathMaxNumNodes, pathMaxNumSamples, motionMaxNumNodes, motionMaxNumSamples, maxNumCells);
            m_worker = std::jthread([this, ompNumThreads, ompDynamic](const std::stop_token stopToken) { WorkerThread(stopToken, ompNumThreads, ompDynamic); });
            #ifdef __linux__
            if (!cpuCoreIDs.empty()) {
                ::cpu_set_t availableCores{};
                ::cpu_set_t cores{};
                if (::pthread_getaffinity_np(m_worker.native_handle(), sizeof(::cpu_set_t), &availableCores) == 0) {
                    for (const auto cpuCoreID : cpuCoreIDs) {
                        if ((cpuCoreID >= 0) && (cpuCoreID < CPU_SETSIZE) && CPU_ISSET(cpuCoreID, &availableCores)) {
                            CPU_SET(cpuCoreID, &cores);
                        }
                    }
                    if (CPU_COUNT(&cores) > 0) {
                        static_cast<void>(::pthread_setaffinity_np(m_worker.native_handle(), sizeof(::cpu_set_t), &cores));
                    }
                }
            }
            #else
            static_cast<void>(cpuCoreIDs);
            #endif
            const sched_param param{};
            static_cast<void>(::pthread_setschedparam(m_worker.native_handle(), SCHED_OTHER, &param));
        }

        /**
         * @brief Destroy the asynchronous receding-horizon planner object.
         */
        ~AsyncRecedingHorizonPlanner() {
            m_worker.request_stop();
        }

        /* Make this class non-copyable */
        AsyncRecedingHorizonPlanner(const AsyncRecedingHorizonPlanner&) = delete;
        AsyncRecedingHorizonPlanner& operator=(const AsyncRecedingHorizonPlanner&) = delete;

        /**
         * @brief Hands new input to the worker and returns the newest output of the worker.
         * @param[in] input Current input.
         * @return Newest published output, valid until the next call of Step().
         */
        [[nodiscard]] const Output& Step(const Input& input) noexcept {
            if (std::isfinite(input.timestamp) && ((std::isfinite(m_lastInputTimestamp) && (input.timestamp != m_lastInputTimestamp)) || !std::isfinite(m_lastInputTimestamp))) {
                m_lastInputTimestamp = input.timestamp;
                m_inbox.Back() = input;
                if (input.reset != 0U) {
                    m_resetCount.fetch_add(1U, std::memory_order_release);
                    m_planner.Interrupt();
                }
                m_inbox.Publish();
                WakeWorker();
            }
            static_cast<void>(m_outbox.Fetch());
            return m_outbox.Front();
        }

        /**
         * @brief Checks whether the planner is currently solving.
         * @return True if the planner is solving, false otherwise.
         */
        [[nodiscard]] bool IsSolving() const noexcept {
            return m_isSolving.load(std::memory_order_acquire);
        }

    private:
        /* RT */
        double m_lastInputTimestamp{std::numeric_limits<double>::quiet_NaN()};   // Timestamp of the last input that was processed by the real-time thread.

        /* Worker */
        mpsv::planner::RecedingHorizonPlannerParameterSet m_plannerParameter;    // Parameter set for the receding-horizon planner.
        mpsv::planner::RecedingHorizonPlannerInput m_plannerInput;               // Input data for the receding-horizon planner.
        mpsv::planner::RecedingHorizonPlannerOutput m_plannerOutput;             // Output data for the receding-horizon planner.
        mpsv::planner::RecedingHorizonPlanner m_planner;                         // Receding-horizon planner that runs in the worker thread. Can be interrupted by RT thread.
        bool m_resetRequired{false};                                             // True if a reset is required, false otherwise.
        std::uint64_t m_lastResetCount{0U};                                      // The last seen reset count.

        /* Shared */
        mpsv::runtime::TripleBuffer<Input> m_inbox;                              // Input buffer: the RT thread writes to it, the worker thread reads from it.
        mpsv::runtime::TripleBuffer<Output> m_outbox;                            // Output buffer: the RT thread reads from it, the worker thread writes to it.
        std::atomic<std::uint64_t> m_wakeCount{0U};                              // Number of times the worker has been woken up.
        std::atomic<std::uint64_t> m_resetCount{0U};                             // Number of times a reset has been commanded.
        std::atomic<bool> m_isSolving{false};                                    // True while the planner is solving.
        std::jthread m_worker;                                                   // Worker thread: must be the last member so it is stopped and joined first on destruction.

        /**
         * @brief Update the planner input and parameter data from the inbox. This function is called by the worker thread.
         * @return True if new input was fetched and the planner data was updated, false otherwise.
         */
        bool UpdatePlannerDataFromInbox() {
            // fetch the newest input from the inbox
            if (!m_inbox.Fetch()) {
                return false;
            }
            const Input& input = m_inbox.Front();

            // check for reset
            const std::uint64_t resetCount{m_resetCount.load(std::memory_order_acquire)};
            m_resetRequired = (resetCount != m_lastResetCount) || (input.reset != 0U);
            if (m_resetRequired) {
                m_lastResetCount = resetCount;
            }

            // update input data
            m_plannerInput.timestamp             = input.timestamp;
            m_plannerInput.originLLA             = input.originLLA;
            m_plannerInput.initialStateAndInput  = input.initialStateAndInput;
            m_plannerInput.finalPose             = input.finalPose;
            m_plannerInput.samplingBoxCenterPose = input.samplingBoxCenterPose;
            m_plannerInput.samplingBoxDimension  = input.samplingBoxDimension;
            m_plannerInput.staticObstacles.clear();
            std::int32_t numVertices{static_cast<std::int32_t>(input.verticesStaticObstacles.size())};
            std::int32_t firstVertex{-1}; // index of previous finite vertex (-1 indicates no previous finite vertex)
            for (std::int32_t i{0}; i < numVertices; ++i) {
                bool finiteVertex{std::isfinite(input.verticesStaticObstacles[i][0U]) && std::isfinite(input.verticesStaticObstacles[i][1U])};
                if ((firstVertex < 0) && finiteVertex) {
                    firstVertex = i;
                } else if ((firstVertex >= 0) && (!finiteVertex || (i == (numVertices - 1)))) {
                    i += static_cast<std::int32_t>((i == (numVertices - 1)) && finiteVertex);
                    std::int32_t polygonSize{i - firstVertex};
                    if (polygonSize < 3) {
                        std::vector<std::array<double, 2U>> invalidVertices = {{0, 0}, {0, 0}, {0, 0}};
                        m_plannerInput.staticObstacles.push_back(mpsv::geometry::StaticObstacle(invalidVertices));
                        break;
                    }
                    std::vector<std::array<double, 2U>> vertices;
                    vertices.reserve(static_cast<std::size_t>(polygonSize));
                    for (std::int32_t j{firstVertex}; j < i; ++j) {
                        vertices.push_back(input.verticesStaticObstacles[j]);
                    }
                    m_plannerInput.staticObstacles.emplace_back(std::move(vertices));
                    firstVertex = -1;
                }
            }

            // update parameter data
            m_plannerParameter.sequentialPlanner.geometry.collisionCheckMaxPositionDeviation = input.parameter.sequentialPlanner.geometry.collisionCheckMaxPositionDeviation;
            m_plannerParameter.sequentialPlanner.geometry.collisionCheckMaxAngleDeviation    = input.parameter.sequentialPlanner.geometry.collisionCheckMaxAngleDeviation;
            m_plannerParameter.sequentialPlanner.geometry.vehicleShape.Clear();
            numVertices = static_cast<std::int32_t>(input.parameter.sequentialPlanner.geometry.verticesVehicleShape.size());
            firstVertex = -1; // index of previous finite vertex (-1 indicates no previous finite vertex)
            std::int32_t numPolygonsAdded{0};
            for (std::int32_t i{0}; i < numVertices; ++i) {
                bool finiteVertex{std::isfinite(input.parameter.sequentialPlanner.geometry.verticesVehicleShape[i][0U]) && std::isfinite(input.parameter.sequentialPlanner.geometry.verticesVehicleShape[i][1U])};
                if ((firstVertex < 0) && finiteVertex) {
                    firstVertex = i;
                } else if ((firstVertex >= 0) && (!finiteVertex || (i == (numVertices - 1)))) {
                    i += static_cast<std::int32_t>((i == (numVertices - 1)) && finiteVertex);
                    std::int32_t polygonSize{i - firstVertex};
                    if (polygonSize < 3) {
                        m_plannerParameter.sequentialPlanner.geometry.vehicleShape.Clear();
                        break;
                    }
                    std::vector<std::array<double, 2U>> vertices;
                    vertices.reserve(static_cast<std::size_t>(polygonSize));
                    for (std::int32_t j{firstVertex}; j < i; ++j) {
                        vertices.push_back(input.parameter.sequentialPlanner.geometry.verticesVehicleShape[j]);
                    }
                    m_plannerParameter.sequentialPlanner.geometry.vehicleShape.Add(vertices);
                    ++numPolygonsAdded;
                    firstVertex = -1;
                }
            }
            if (!numPolygonsAdded) {
                m_plannerParameter.sequentialPlanner.geometry.vehicleShape.Clear();
            }
            m_plannerParameter.sequentialPlanner.geometry.skeletalPoints.clear();
            for (std::size_t k{0U}; k < input.parameter.sequentialPlanner.geometry.skeletalPoints.size(); ++k) {
                const double x{input.parameter.sequentialPlanner.geometry.skeletalPoints[k][0U]};
                const double y{input.parameter.sequentialPlanner.geometry.skeletalPoints[k][1U]};
                if (std::isfinite(x) && std::isfinite(y)) {
                    m_plannerParameter.sequentialPlanner.geometry.skeletalPoints.push_back(input.parameter.sequentialPlanner.geometry.skeletalPoints[k]);
                }
            }
            m_plannerParameter.sequentialPlanner.costMap.resolution                         = input.parameter.sequentialPlanner.costMap.resolution;
            m_plannerParameter.sequentialPlanner.costMap.distanceScale                      = input.parameter.sequentialPlanner.costMap.distanceScale;
            m_plannerParameter.sequentialPlanner.costMap.distanceDecay                      = input.parameter.sequentialPlanner.costMap.distanceDecay;
            m_plannerParameter.sequentialPlanner.metric.weightPsi                           = input.parameter.sequentialPlanner.metric.weightPsi;
            m_plannerParameter.sequentialPlanner.metric.weightSway                          = input.parameter.sequentialPlanner.metric.weightSway;
            m_plannerParameter.sequentialPlanner.metric.weightReverseScale                  = input.parameter.sequentialPlanner.metric.weightReverseScale;
            m_plannerParameter.sequentialPlanner.metric.weightReverseDecay                  = input.parameter.sequentialPlanner.metric.weightReverseDecay;
            m_plannerParameter.sequentialPlanner.model.matF                                 = input.parameter.sequentialPlanner.model.matF;
            m_plannerParameter.sequentialPlanner.model.matB                                 = input.parameter.sequentialPlanner.model.matB;
            m_plannerParameter.sequentialPlanner.model.vecTimeconstantsXYN                  = input.parameter.sequentialPlanner.model.vecTimeconstantsXYN;
            m_plannerParameter.sequentialPlanner.model.vecTimeconstantsInput                = input.parameter.sequentialPlanner.model.vecTimeconstantsInput;
            m_plannerParameter.sequentialPlanner.model.lowerLimitXYN                        = input.parameter.sequentialPlanner.model.lowerLimitXYN;
            m_plannerParameter.sequentialPlanner.model.upperLimitXYN                        = input.parameter.sequentialPlanner.model.upperLimitXYN;
            m_plannerParameter.sequentialPlanner.pathPlanner.periodGoalSampling             = input.parameter.sequentialPlanner.pathPlanner.periodGoalSampling;
            m_plannerParameter.sequentialPlanner.motionPlanner.samplingRangePosition        = input.parameter.sequentialPlanner.motionPlanner.samplingRangePosition;
            m_plannerParameter.sequentialPlanner.motionPlanner.samplingRangeAngle           = input.parameter.sequentialPlanner.motionPlanner.samplingRangeAngle;
            m_plannerParameter.sequentialPlanner.motionPlanner.periodGoalSampling           = input.parameter.sequentialPlanner.motionPlanner.periodGoalSampling;
            m_plannerParameter.sequentialPlanner.motionPlanner.sampletime                   = input.parameter.sequentialPlanner.motionPlanner.sampletime;
            m_plannerParameter.sequentialPlanner.motionPlanner.maxInputPathLength           = input.parameter.sequentialPlanner.motionPlanner.maxInputPathLength;
            m_plannerParameter.sequentialPlanner.motionPlanner.controller.maxRadiusX        = input.parameter.sequentialPlanner.motionPlanner.controller.maxRadiusX;
            m_plannerParameter.sequentialPlanner.motionPlanner.controller.maxRadiusY        = input.parameter.sequentialPlanner.motionPlanner.controller.maxRadiusY;
            m_plannerParameter.sequentialPlanner.motionPlanner.controller.maxRadiusPsi      = input.parameter.sequentialPlanner.motionPlanner.controller.maxRadiusPsi;
            m_plannerParameter.sequentialPlanner.motionPlanner.controller.minRadiusPosition = input.parameter.sequentialPlanner.motionPlanner.controller.minRadiusPosition;
            m_plannerParameter.sequentialPlanner.motionPlanner.controller.matK              = input.parameter.sequentialPlanner.motionPlanner.controller.matK;
            m_plannerParameter.sequentialPlanner.motionPlanner.regionOfAttraction.rangePose = input.parameter.sequentialPlanner.motionPlanner.regionOfAttraction.rangePose;
            m_plannerParameter.sequentialPlanner.motionPlanner.regionOfAttraction.rangeUVR  = input.parameter.sequentialPlanner.motionPlanner.regionOfAttraction.rangeUVR;
            m_plannerParameter.sequentialPlanner.motionPlanner.regionOfAttraction.rangeXYN  = input.parameter.sequentialPlanner.motionPlanner.regionOfAttraction.rangeXYN;
            m_plannerParameter.recedingHorizonPlanner.maxComputationTimePathOnReset         = input.parameter.recedingHorizonPlanner.maxComputationTimePathOnReset;
            m_plannerParameter.recedingHorizonPlanner.maxComputationTimeMotionOnReset       = input.parameter.recedingHorizonPlanner.maxComputationTimeMotionOnReset;
            m_plannerParameter.recedingHorizonPlanner.maxComputationTimePath                = input.parameter.recedingHorizonPlanner.maxComputationTimePath;
            m_plannerParameter.recedingHorizonPlanner.maxComputationTimeMotion              = input.parameter.recedingHorizonPlanner.maxComputationTimeMotion;
            m_plannerParameter.recedingHorizonPlanner.additionalAheadPlanningTime           = input.parameter.recedingHorizonPlanner.additionalAheadPlanningTime;
            m_plannerParameter.recedingHorizonPlanner.additionalTrajectoryDuration          = input.parameter.recedingHorizonPlanner.additionalTrajectoryDuration;
            m_plannerParameter.recedingHorizonPlanner.timeKeepPastTrajectory                = input.parameter.recedingHorizonPlanner.timeKeepPastTrajectory;
            return true;
        }

        /**
         * @brief Update the outbox from the planner output. This function is called by the worker thread.
         */
        void UpdateOutboxFromPlannerOutput() {
            // get the outbox slot that can be written to
            auto& output = m_outbox.Back();

            // update output data
            output.timestamp                                 = m_plannerOutput.timestamp;
            output.errorCode                                 = static_cast<std::uint8_t>(m_plannerOutput.errorCode);
            output.performedReset                            = m_plannerOutput.performedReset ? 1U : 0U;
            output.reserved                                  = {0U};
            output.originLLA                                 = m_plannerOutput.originLLA;
            const std::size_t nT                             = std::min(m_plannerOutput.trajectory.size(), output.trajectory.size());
            output.numTrajectoryPoints                       = static_cast<std::int32_t>(nT);
            output.trajectoryTruncated                       = (m_plannerOutput.trajectory.size() > output.trajectory.size()) ? 1U : 0U;
            output.sampletime                                = m_plannerOutput.sampletime;
            std::copy_n(m_plannerOutput.trajectory.begin(), nT, output.trajectory.begin());
            std::fill(output.trajectory.begin() + nT, output.trajectory.end(), std::array<double, 12U>{0.0});
            const std::size_t nP                             = std::min(m_plannerOutput.pathPlanner.path.size(), output.pathPlanner.path.size());
            output.pathPlanner.numPoses                      = static_cast<std::int32_t>(nP);
            output.pathPlanner.pathTruncated                 = (m_plannerOutput.pathPlanner.path.size() > output.pathPlanner.path.size()) ? 1U : 0U;
            std::copy_n(m_plannerOutput.pathPlanner.path.begin(), nP, output.pathPlanner.path.begin());
            std::fill(output.pathPlanner.path.begin() + nP, output.pathPlanner.path.end(), std::array<double, 3U>{0.0});
            output.pathPlanner.goalReached                   = m_plannerOutput.pathPlanner.goalReached ? 1U : 0U;
            output.pathPlanner.reserved                      = {0U};
            output.pathPlanner.numberOfPerformedIterations   = m_plannerOutput.pathPlanner.numberOfPerformedIterations;
            output.pathPlanner.timestampOfComputationUTC     = m_plannerOutput.pathPlanner.timestampOfComputationUTC;
            output.pathPlanner.cost                          = m_plannerOutput.pathPlanner.cost;
            const std::size_t nM                             = std::min(m_plannerOutput.motionPlanner.referencePath.size(), output.motionPlanner.referencePath.size());
            output.motionPlanner.numPoses                    = static_cast<std::int32_t>(nM);
            output.motionPlanner.referencePathTruncated      = (m_plannerOutput.motionPlanner.referencePath.size() > output.motionPlanner.referencePath.size()) ? 1U : 0U;
            std::copy_n(m_plannerOutput.motionPlanner.referencePath.begin(), nM, output.motionPlanner.referencePath.begin());
            std::fill(output.motionPlanner.referencePath.begin() + nM, output.motionPlanner.referencePath.end(), std::array<double, 3U>{0.0});
            output.motionPlanner.goalReached                 = (m_plannerOutput.motionPlanner.goalReached) ? 1U : 0U;
            output.motionPlanner.reserved                    = {0U};
            output.motionPlanner.numberOfPerformedIterations = m_plannerOutput.motionPlanner.numberOfPerformedIterations;
            output.motionPlanner.timestampOfComputationUTC   = m_plannerOutput.motionPlanner.timestampOfComputationUTC;
            output.motionPlanner.cost                        = m_plannerOutput.motionPlanner.cost;

            // publish the filled outbox slot
            m_outbox.Publish();
        }

        /**
         * @brief Main thread function for the worker.
         * @param[in] stopToken Token to check for stop requests.
         * @param[in] ompNumThreads The number of threads to be used for parallel computing (OMP_NUM_THREADS). This value is only set if it's greater than zero!
         * @param[in] ompDynamic Greater than zero if dynamic adjustment of the number of threads should be enabled for parallel computing or zero to disable dynamic adjustment (OMP_DYNAMIC). If this value is set less than 0, this parameter is ignored.
         */
        void WorkerThread(const std::stop_token stopToken, std::int32_t ompNumThreads, std::int32_t ompDynamic){
            if (ompNumThreads > 0) {
                ::omp_set_num_threads(static_cast<int>(ompNumThreads));
            }
            if (ompDynamic >= 0) {
                ::omp_set_dynamic(static_cast<int>(ompDynamic));
            }

            // stop callback to interrupt the algorithm and wake the worker
            const std::stop_callback onStop{stopToken, [this]() noexcept {
                m_planner.Interrupt();
                WakeWorker();
            }};

            std::uint64_t seenWakeCount{0U};
            while (!stopToken.stop_requested()) {
                // wait until new input is available or a stop is requested
                m_wakeCount.wait(seenWakeCount, std::memory_order_acquire);
                seenWakeCount = m_wakeCount.load(std::memory_order_acquire);
                if (stopToken.stop_requested()) {
                    break;
                }

                // run planning algorithm if new input is available
                m_isSolving.store(true, std::memory_order_release);
                if (UpdatePlannerDataFromInbox()) {
                    m_planner.Solve(m_plannerOutput, m_plannerInput, m_plannerParameter, m_resetRequired);
                    UpdateOutboxFromPlannerOutput();
                }
                m_isSolving.store(false, std::memory_order_release);
            }
        }

        /**
         * @brief Wakes the worker thread if it is waiting for new input.
         */
        void WakeWorker() noexcept {
            m_wakeCount.fetch_add(1U, std::memory_order_release);
            m_wakeCount.notify_one();
        }
};


} /* namespace: mpsv::planner */
