#include <mpsv/mpsv.hpp>
#include <ExampleAsyncRecedingHorizonPlanning.hpp>


int main(int, char**) {
    // construct and start the receding-horizon planner
    constexpr std::int16_t pathMaxNumNodes      = 200;
    constexpr std::uint32_t pathMaxNumSamples   = 1000000U;
    constexpr std::int16_t motionMaxNumNodes    = 200U;
    constexpr std::uint32_t motionMaxNumSamples = 1000000U;
    constexpr std::uint32_t maxNumCells         = 4096U * 4096U;
    constexpr std::int32_t ompNumThreads        = -1; // ignore
    constexpr std::int32_t ompDynamic           = -1; // ignore
    std::vector<std::int32_t> cpuCoreIDs        = {}; // ignore
    mpsv::planner::AsyncRecedingHorizonPlanner planner(pathMaxNumNodes, pathMaxNumSamples, motionMaxNumNodes, motionMaxNumSamples, maxNumCells, ompNumThreads, ompDynamic, cpuCoreIDs);

    // run the loop
    mpsv::runtime::PerformanceCounter timer;
    constexpr int kMaxIter{30};
    double timestamp{0.0};
    for (int i{0}; i != kMaxIter; ++i) {
        // test input including reset
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        if (i < 20) {
            timestamp = timer.TimeToStart();
        }
        mpsv::planner::AsyncRecedingHorizonPlannerInput dataIn = example::GetInput(timestamp);
        if (10 == i) {
            std::cerr << "RESET\n";
            dataIn.reset = 1U;
        }

        // interact with the planner
        const auto& dataOut = planner.Step(dataIn);
        const bool isSolving = planner.IsSolving();

        // print result
        std::cout << i + 1 << "/" << kMaxIter << " (t=" << timestamp << ")" <<
                     ": isSolving=" << static_cast<std::int32_t>(isSolving) <<
                     ", errorCode=" << static_cast<std::int32_t>(dataOut.errorCode) <<
                     ", performedReset=" << static_cast<std::int32_t>(dataOut.performedReset) <<
                     ", timestamp=" << dataOut.timestamp <<
                     ", sampletime=" << dataOut.sampletime <<
                     ", trajectory=" << dataOut.numTrajectoryPoints << " points\n";
    }
    return 0;
}
