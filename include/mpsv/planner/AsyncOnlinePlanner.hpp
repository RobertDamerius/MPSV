#pragma once


#include <mpsv/common/Common.hpp>
#include <mpsv/runtime/WorkerThread.hpp>
#include <mpsv/runtime/PerformanceCounter.hpp>
#include <mpsv/common/ErrorCode.hpp>
#include <mpsv/planner/OnlinePlanner.hpp>
#include <mpsv/planner/AsyncOnlinePlannerInput.hpp>
#include <mpsv/planner/AsyncOnlinePlannerOutput.hpp>
#include <mpsv/planner/AsyncOnlinePlannerParameterSet.hpp>


namespace mpsv::planner {


/**
 * @brief This class runs the online planner in a separate thread and continuously solves sequential planning problems (path + motion planning).
 * It solves motion planning problems for a future timepoint and merges the solution trajectory seamless with the previous solution. An overwritable
 * callback member function informs about new output data.
 * @note Calls to @ref Start, @ref Stop and @ref SetInput must not run concurrently.
 * @note A derived class whose callback accesses derived members must call @ref Stop from its destructor before those members are destroyed.
 */
class AsyncOnlinePlanner {
    public:
        /**
         * @brief Construct a new asynchronous online planner object.
         */
        AsyncOnlinePlanner() noexcept {
            ::pthread_mutexattr_t attr;
            static_cast<void>(::pthread_mutexattr_init(&attr));
            static_cast<void>(::pthread_mutexattr_setprotocol(&attr, PTHREAD_PRIO_INHERIT));
            static_cast<void>(::pthread_mutex_init(&m_mtxData, &attr));
            static_cast<void>(::pthread_mutexattr_destroy(&attr));
            m_dataOut.errorCode = mpsv::error_code::ASYNCONLINEPLANNER_OUTPUT_NOT_AVAILABLE;
            m_newInputData = false;
            m_terminate = false;
            m_started = false;
        }

        /**
         * @brief Destroy the asynchronous online planner object.
         * @details Calls the @ref Stop member function.
         */
        virtual ~AsyncOnlinePlanner() noexcept {
            Stop();
            static_cast<void>(::pthread_mutex_destroy(&m_mtxData));
        }

        /* Make this class non-copyable */
        AsyncOnlinePlanner(const AsyncOnlinePlanner&) = delete;
        AsyncOnlinePlanner& operator=(const AsyncOnlinePlanner&) = delete;

        /**
         * @brief Start the asynchronous online planner.
         * @param[in] pathMaxNumNodes Maximum number of nodes to be used in the tree (path planner).
         * @param[in] pathMaxNumSamples Maximum number of random samples to be generated in advance (path planner).
         * @param[in] motionMaxNumNodes Maximum number of nodes to be used in the tree (motion planner).
         * @param[in] motionMaxNumSamples Maximum number of random samples to be generated in advance (motion planner).
         * @param[in] maxNumCells Maximum number of cells to be used in the cost map.
         * @param[in] threadPriority The priority to be set for the thread (1: low, 99: high).
         * @param[in] ompNumThreads The number of threads to be used for parallel computing (OMP_NUM_THREADS). This value is only set if it's greater than zero!
         * @param[in] ompDynamic Greater than zero if dynamic adjustment of the number of threads should be enabled for parallel computing or zero to disable dynamic adjustment (OMP_DYNAMIC). If this value is set less than 0, this parameter is ignored.
         * @param[in] cpuCoreIDs (linux-only) List of CPU cores on which the worker thread is eligible to run. Only IDs in range and available to the worker are used.
         * @details If the planner has already been started, this call does nothing. Call @ref Stop before calling @ref Start again to reconfigure it.
         */
        void Start(std::int16_t pathMaxNumNodes, std::uint32_t pathMaxNumSamples, std::int16_t motionMaxNumNodes, std::uint32_t motionMaxNumSamples, std::uint32_t maxNumCells, std::int32_t threadPriority, std::int32_t ompNumThreads, std::int32_t ompDynamic, std::vector<std::int32_t> cpuCoreIDs) noexcept {
            if (!m_started) {
                m_terminate = false;
                static_cast<void>(::pthread_mutex_lock(&m_mtxData));
                m_dataIn.Clear();
                m_dataParam.Clear();
                m_dataOut.Clear();
                m_dataOut.errorCode = mpsv::error_code::ASYNCONLINEPLANNER_OUTPUT_NOT_AVAILABLE;
                m_newInputData = false;
                static_cast<void>(::pthread_mutex_unlock(&m_mtxData));
                m_onlinePlanner.Reconfigure(pathMaxNumNodes, pathMaxNumSamples, motionMaxNumNodes, motionMaxNumSamples, maxNumCells);
                m_workerThread.Start(std::bind(&AsyncOnlinePlanner::WorkerThreadRun, this), threadPriority, ompNumThreads, ompDynamic, cpuCoreIDs);
                m_started = true;
            }
        }

        /**
         * @brief Stop the asynchronous online planner.
         */
        void Stop() noexcept {
            if (m_started) {
                m_terminate = true;
                m_onlinePlanner.Interrupt();
                m_workerThread.Stop();
                static_cast<void>(::pthread_mutex_lock(&m_mtxData));
                m_dataIn.Clear();
                m_dataParam.Clear();
                m_dataOut.Clear();
                m_dataOut.errorCode = mpsv::error_code::ASYNCONLINEPLANNER_OUTPUT_NOT_AVAILABLE;
                m_newInputData = false;
                static_cast<void>(::pthread_mutex_unlock(&m_mtxData));
                m_terminate = false;
                m_started = false;
            }
        }

        /**
         * @brief Set new input and parameter data for the asynchronous online planner.
         * @param[in] input The new input data to be set. Scalar fields are copied and container members are swapped with internal storage; after the call, containers hold the previous internal data.
         * @param[in] parameter The new parameter data to be set. Parameter values are copied and selected containers are swapped with internal storage; after the call, those containers hold the previous internal data.
         * @details The worker thread is suspended or resumed depending on the enable-flag of the input.
         * @note The timestamp of the input data is used as time source for online trajectory calculation. The output timestamp relates to this time source.
         * @note The static obstacles used for planning always relate to the latest input data.
         * @note The geographical origin used for planning always relate to the latest input data.
         */
        void SetInput(mpsv::planner::AsyncOnlinePlannerInput& input, mpsv::planner::AsyncOnlinePlannerParameterSet& parameter) noexcept {
            static_cast<void>(::pthread_mutex_lock(&m_mtxData));
            bool suspendWorkerThread{!input.enable};
            input.reset |= suspendWorkerThread; // reset is required when going into standby and later leaving the standby mode
            input.reset |= m_dataIn.reset; // make sure the reset is not lost if SetInput is called with high frequency
            bool interruptPlanner{input.reset || suspendWorkerThread};
            input.MoveTo(m_dataIn);
            parameter.MoveTo(m_dataParam);
            m_newInputData = true;
            if (suspendWorkerThread) {
                m_workerThread.Suspend();
            } else {
                m_workerThread.Resume();
            }
            if (interruptPlanner) {
                m_onlinePlanner.Interrupt();
            }
            static_cast<void>(::pthread_mutex_unlock(&m_mtxData));
        }

        /**
         * @brief Get the current output of the asynchronous online planner.
         * @return The output of the asynchronous online planner.
         */
        [[nodiscard]] mpsv::planner::AsyncOnlinePlannerOutput GetOutput() {
            mpsv::planner::AsyncOnlinePlannerOutput result;
            static_cast<void>(::pthread_mutex_lock(&m_mtxData));
            result = m_dataOut;
            result.threadState = m_workerThread.GetState();
            static_cast<void>(::pthread_mutex_unlock(&m_mtxData));
            return result;
        }

    protected:
        /**
         * @brief This function is called from inside the worker thread of the planner, if a planning problem has been solved and new
         * output data is available. The actual data is obtained via @ref GetOutput.
         * @note Do not call @ref Start, @ref Stop or @ref SetInput from this callback.
         */
        virtual void CallbackNewOutputAvailable() {}

    private:
        mpsv::runtime::WorkerThread m_workerThread;                  // The internal worker thread.
        mpsv::planner::OnlinePlanner m_onlinePlanner;                // The online sequential planner.
        std::atomic<bool> m_terminate{false};                        // True if the asynchronous online planner should be terminated, false otherwise.
        bool m_started{false};                                       // True if the asynchronous online planner has been started, false otherwise.
        bool m_newInputData{false};                                  // Thread-safe flag to indicate that new data has been set via @ref SetInput.
        mpsv::planner::AsyncOnlinePlannerInput m_dataIn;             // Thread-safe input data storage.
        mpsv::planner::AsyncOnlinePlannerParameterSet m_dataParam;   // Thread-safe parameter data storage.
        mpsv::planner::AsyncOnlinePlannerOutput m_dataOut;           // Thread-safe output data storage.
        ::pthread_mutex_t m_mtxData;                                 // Protect @ref m_newInputData, @ref m_dataIn, @ref m_dataParam and @ref m_dataOut.

        /**
         * @brief The callback function that is executed if the next asynchronous step calculation is performed by the worker thread.
         */
        void WorkerThreadRun() noexcept {
            if (m_terminate) {
                return;
            }

            // Local storage
            mpsv::planner::AsyncOnlinePlannerInput dataIn;
            mpsv::planner::AsyncOnlinePlannerParameterSet dataParam;
            mpsv::planner::AsyncOnlinePlannerOutput dataOut;

            // Copy thread-safe input data to local storage
            static_cast<void>(::pthread_mutex_lock(&m_mtxData));
            m_dataIn.MoveTo(dataIn);
            m_dataParam.MoveTo(dataParam);
            m_dataIn.reset = !m_dataIn.enable;
            m_newInputData = false;
            static_cast<void>(::pthread_mutex_unlock(&m_mtxData));

            // Solve the planning problem
            if (dataIn.enable) {
                m_onlinePlanner.Solve(dataOut, dataIn, dataParam, dataIn.reset);
            }

            // Move result to internal database and check for new data and thread suspension
            static_cast<void>(::pthread_mutex_lock(&m_mtxData));
            bool solveFailed{dataOut.errorCode != mpsv::error_code::NONE};
            bool suspendRequested{!dataIn.enable};
            m_dataIn.reset |= solveFailed || suspendRequested;
            if (!m_newInputData) {
                m_workerThread.Suspend();
            }
            dataOut.MoveTo(m_dataOut);
            static_cast<void>(::pthread_mutex_unlock(&m_mtxData));
            CallbackNewOutputAvailable();
        }
};


} /* namespace: mpsv::planner */
