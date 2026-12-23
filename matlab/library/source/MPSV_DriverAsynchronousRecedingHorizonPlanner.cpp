#include <MPSV_DriverAsynchronousRecedingHorizonPlanner.hpp>
#include <mpsv_mpsv.hpp>
#include <cstring>
#include <vector>


void MPSV_AsynchronousRecedingHorizonPlannerInitialize(void** const workVector, const std::int16_t pathMaxNumNodes, const std::uint32_t pathMaxNumSamples, const std::int16_t motionMaxNumNodes, const std::uint32_t motionMaxNumSamples, const std::uint32_t maxNumCells, const std::int32_t ompNumThreads, const std::int32_t ompDynamic, const std::int32_t* const cpuCoreIDs, const std::uint32_t numCPUCoreIDs) {
    if (workVector == nullptr) {
        return;
    }
    std::vector<std::int32_t> cpuCoreIDsVec;
    if ((cpuCoreIDs != nullptr) && (numCPUCoreIDs > 0)) {
        cpuCoreIDsVec.assign(cpuCoreIDs, cpuCoreIDs + numCPUCoreIDs);
    }
    mpsv::planner::AsyncRecedingHorizonPlanner* const wrapper{new mpsv::planner::AsyncRecedingHorizonPlanner(pathMaxNumNodes, pathMaxNumSamples, motionMaxNumNodes, motionMaxNumSamples, maxNumCells, ompNumThreads, ompDynamic, cpuCoreIDsVec)};
    *workVector = static_cast<void*>(wrapper);
}

void MPSV_AsynchronousRecedingHorizonPlannerTerminate(void* const workVector) {
    if (workVector == nullptr) {
        return;
    }
    mpsv::planner::AsyncRecedingHorizonPlanner* const wrapper{static_cast<mpsv::planner::AsyncRecedingHorizonPlanner*>(workVector)};
    delete wrapper;
}

void MPSV_AsynchronousRecedingHorizonPlannerStep(void* const workVector, std::uint8_t* const isSolving, std::uint8_t* const serializedOutput, const std::uint8_t* const serializedInput) noexcept {
    if ((workVector == nullptr) || (isSolving == nullptr) || (serializedOutput == nullptr) || (serializedInput == nullptr)) {
        return;
    }
    mpsv::planner::AsyncRecedingHorizonPlanner* const wrapper{static_cast<mpsv::planner::AsyncRecedingHorizonPlanner*>(workVector)};
    mpsv::planner::AsyncRecedingHorizonPlannerInput in{};
    std::memcpy(&in, serializedInput, sizeof(in));
    const mpsv::planner::AsyncRecedingHorizonPlannerOutput& result = wrapper->Step(in);
    std::memcpy(serializedOutput, &result, sizeof(result));
    *isSolving = wrapper->IsSolving();
}
