#include <MPSV_DriverPathPlanner.hpp>
#include <MPSV_WrapperPathPlanner.hpp>
#include <cstring>


void MPSV_PathPlannerInitialize(void** const workVector, const std::int16_t maxNumNodes, const std::uint32_t maxNumSamples, const std::uint32_t maxNumCells) {
    if (workVector == nullptr) {
        return;
    }
    MPSV_WrapperPathPlanner* const wrapper{new MPSV_WrapperPathPlanner()};
    wrapper->Initialize(maxNumNodes, maxNumSamples, maxNumCells);
    *workVector = static_cast<void*>(wrapper);
}

void MPSV_PathPlannerTerminate(void* const workVector) {
    if (workVector == nullptr) {
        return;
    }
    MPSV_WrapperPathPlanner* const wrapper{static_cast<MPSV_WrapperPathPlanner*>(workVector)};
    wrapper->Terminate();
    delete wrapper;
}

void MPSV_PathPlannerStep(void* const workVector, std::uint8_t* const serializedDataOut, const std::uint8_t* const serializedDataIn) noexcept {
    if ((workVector == nullptr) || (serializedDataOut == nullptr) || (serializedDataIn == nullptr)) {
        return;
    }
    MPSV_WrapperPathPlanner* const wrapper{static_cast<MPSV_WrapperPathPlanner*>(workVector)};
    serialization_path_planner_input in{};
    std::memcpy(&in, serializedDataIn, sizeof(in));
    serialization_path_planner_output out{};
    wrapper->Step(&out, &in);
    std::memcpy(serializedDataOut, &out, sizeof(out));
}
