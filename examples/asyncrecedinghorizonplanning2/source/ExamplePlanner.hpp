#pragma once


#include <mpsv/mpsv.hpp>
#include <ExampleAsyncRecedingHorizonPlanning2.hpp>


// define a custom class that inherits from the asynchronous receding-horizon planner
class ExamplePlanner: protected mpsv::planner::AsyncRecedingHorizonPlanner {
    public:
        /**
         * @brief Destroy the example planner.
         */
        ~ExamplePlanner() override {
            Stop();
        }

        /* make some member function public again */
        using mpsv::planner::AsyncRecedingHorizonPlanner::SetInput;
        using mpsv::planner::AsyncRecedingHorizonPlanner::GetOutput;

        /**
         * @brief Start the custom example planner.
         */
        void Start() {
            constexpr std::int16_t pathMaxNumNodes{200};
            constexpr std::uint32_t pathMaxNumSamples{1000000U};
            constexpr std::int16_t motionMaxNumNodes{200};
            constexpr std::uint32_t motionMaxNumSamples{1000000U};
            constexpr std::uint32_t maxNumCells{4096U * 4096U};
            constexpr std::int32_t threadPriority{20};
            constexpr std::int32_t ompNumThreads{-1}; // ignore
            constexpr std::int32_t ompDynamic{-1}; // ignore
            std::vector<std::int32_t> cpuCoreIDs; // ignore
            mpsv::planner::AsyncRecedingHorizonPlanner::Start(pathMaxNumNodes, pathMaxNumSamples, motionMaxNumNodes, motionMaxNumSamples, maxNumCells, threadPriority, ompNumThreads, ompDynamic, cpuCoreIDs);
        }

        /**
         * @brief Stop the custom example planner.
         */
        void Stop() {
            mpsv::planner::AsyncRecedingHorizonPlanner::Stop();
        }
};
