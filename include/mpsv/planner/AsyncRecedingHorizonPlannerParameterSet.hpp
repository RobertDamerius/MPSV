#pragma once


#include <mpsv/common/Common.hpp>
#include <mpsv/planner/RecedingHorizonPlannerParameterSet.hpp>
#include <mpsv/common/ErrorCode.hpp>


namespace mpsv::planner {


/**
 * @brief This class represents the parameter set for the asynchronous receding-horizon planning algorithm (receding-horizon sequential planner).
 */
class AsyncRecedingHorizonPlannerParameterSet: public mpsv::planner::RecedingHorizonPlannerParameterSet {};


} /* namespace: mpsv::planner */
