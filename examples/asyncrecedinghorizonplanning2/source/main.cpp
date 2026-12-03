#include <ExamplePlanner.hpp>
#include <ExampleAsyncRecedingHorizonPlanning2.hpp>


int main(int, char**) {
    // construct and start the planner
    ExamplePlanner planner;
    planner.Start();

    // get input data and save to file
    mpsv::runtime::PerformanceCounter timer;
    mpsv::planner::AsyncRecedingHorizonPlannerInput dataIn = example::GetInput(timer.TimeToStart());
    mpsv::planner::AsyncRecedingHorizonPlannerParameterSet parameter = example::GetParameterSet();
    mpsv::logging::File f;
    std::string filename = example::GetDataFilename();
    if (f.Open(filename)) {
        parameter.WriteToFile(f, "parameter.");
        dataIn.WriteToFile(f, "input.");
        f.Close();
    } else {
        std::cerr << "Failed to open output file: " << filename << "\n";
    }

    double lastOutputTimestamp{};
    bool haveOutputTimestamp{false};
    auto pollOutput = [&]() {
        mpsv::planner::AsyncRecedingHorizonPlannerOutput dataOut = planner.GetOutput();
        if ((dataOut.errorCode == mpsv::error_code::ASYNCRECEDINGHORIZONPLANNER_OUTPUT_NOT_AVAILABLE) ||
            (haveOutputTimestamp && (dataOut.timestamp == lastOutputTimestamp))) {
            return;
        }

        haveOutputTimestamp = true;
        lastOutputTimestamp = dataOut.timestamp;
        std::cout << "threadState=" << mpsv::to_string(dataOut.threadState) <<
                     ", errorCode=" << static_cast<std::int32_t>(dataOut.errorCode) <<
                     ", performedReset=" << dataOut.performedReset <<
                     ", timestamp=" << dataOut.timestamp <<
                     ", sampletime=" << dataOut.sampletime <<
                     ", trajectory=" << dataOut.trajectory.size() << " points\n";

        constexpr bool appendData{true};
        if (f.Open(filename, appendData)) {
            dataOut.WriteToFile(f, "examplePlanner.");
            f.Close();
        } else {
            std::cerr << "Failed to open output file: " << filename << "\n";
        }
    };

    // set new input data for the next 120 seconds
    for (int i{0}; i != 120; ++i) {
        dataIn = example::GetInput(timer.TimeToStart());
        parameter = example::GetParameterSet();
        planner.SetInput(dataIn, parameter);
        for (int j{0}; j != 10; ++j) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            pollOutput();
        }
    }

    // wait and bring the planner into standby mode
    for (int i{0}; i != 50; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        pollOutput();
    }
    dataIn = example::GetInput(timer.TimeToStart());
    dataIn.enable = false;
    parameter = example::GetParameterSet();
    planner.SetInput(dataIn, parameter);

    // sleep for another second and stop the planner
    for (int i{0}; i != 10; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        pollOutput();
    }
    planner.Stop();
    return 0;
}
