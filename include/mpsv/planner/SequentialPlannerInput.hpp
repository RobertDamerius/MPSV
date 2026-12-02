#pragma once


#include <mpsv/common/Common.hpp>
#include <mpsv/geometry/StaticObstacle.hpp>
#include <mpsv/geometry/OrientedBox.hpp>
#include <mpsv/logging/File.hpp>
#include <mpsv/common/ErrorCode.hpp>


namespace mpsv::planner {


/**
 * @brief This class represents the input to the sequential planning algorithm.
 */
class SequentialPlannerInput {
    public:
        std::array<double, 12U> initialStateAndInput{};                // Initial state and input given as {x,y,psi,u,v,r,X,Y,N,Xc,Yc,Nc}.
        std::array<double, 3U> finalPose{};                            // The final pose given as {x,y,psi}.
        std::array<double, 2U> originOldToNew{};                       // Translation between two consecutive problems. If the origin of the previous problem is different to the origin of the new problem, then the tree must be transformed during a warm start. This vector specifies the position of the new origin with respect to the old origin (vector from old origin to new origin).
        std::array<double, 3U> samplingBoxCenterPose{};                // Center pose of the sampling box given as {x,y,psi}. The angle indicates the orientation of the box.
        std::array<double, 2U> samplingBoxDimension{};                 // Positive dimensions (> 0) of the sampling box along major and minor axes.
        std::vector<mpsv::geometry::StaticObstacle> staticObstacles;   // List of static obstacles, where each vertex is given as {x,y}.

        /**
         * @brief Check whether the attributes are valid.
         * @return mpsv::error_code::NONE if all attributes are valid, a non-zero error code otherwise.
         */
        [[nodiscard]] error_code IsValid() const noexcept {
            if (!(std::isfinite(initialStateAndInput[0U]) &&
                  std::isfinite(initialStateAndInput[1U]) &&
                  std::isfinite(initialStateAndInput[2U]) &&
                  std::isfinite(initialStateAndInput[3U]) &&
                  std::isfinite(initialStateAndInput[4U]) &&
                  std::isfinite(initialStateAndInput[5U]) &&
                  std::isfinite(initialStateAndInput[6U]) &&
                  std::isfinite(initialStateAndInput[7U]) &&
                  std::isfinite(initialStateAndInput[8U]) &&
                  std::isfinite(initialStateAndInput[9U]) &&
                  std::isfinite(initialStateAndInput[10U]) &&
                  std::isfinite(initialStateAndInput[11U])))
                return error_code::INPUT_INITIAL_STATE_AND_INPUT;
            if (!(std::isfinite(finalPose[0U]) &&
                  std::isfinite(finalPose[1U]) &&
                  std::isfinite(finalPose[2U])))
                return error_code::INPUT_FINAL_POSE;
            if (!(std::isfinite(originOldToNew[0U]) &&
                  std::isfinite(originOldToNew[1U])))
                return error_code::INPUT_ORIGIN_OLD_TO_NEW;
            if (!(std::isfinite(samplingBoxCenterPose[0U]) &&
                  std::isfinite(samplingBoxCenterPose[1U]) &&
                  std::isfinite(samplingBoxCenterPose[2U])))
                return error_code::INPUT_SAMPLING_BOX_CENTER_POSE;
            if (!(std::isfinite(samplingBoxDimension[0U]) &&
                  std::isfinite(samplingBoxDimension[1U]) &&
                  (samplingBoxDimension[0U] > 0.0) &&
                  (samplingBoxDimension[1U] > 0.0)))
                return error_code::INPUT_SAMPLING_BOX_DIMENSION;
            mpsv::geometry::OrientedBox box;
            box.Create(samplingBoxCenterPose, samplingBoxDimension);
            if (!box.IsInside(initialStateAndInput)) {
                return error_code::INPUT_INITIAL_STATE_NOT_INSIDE_SAMPLING_BOX;
            }
            if (!box.IsInside(finalPose)) {
                return error_code::INPUT_FINAL_POSE_NOT_INSIDE_SAMPLING_BOX;
            }
            for (auto&& obstacle : staticObstacles) {
                if (!obstacle.IsValid()) {
                    return error_code::INPUT_STATIC_OBSTACLES;
                }
            }
            return error_code::NONE;
        }

        /**
         * @brief Write data to the log file.
         * @param[in] file The log file to which to write the data to.
         * @param[in] preString A pre-string to be inserted at the beginning of variable names.
         */
        void WriteToFile(mpsv::logging::File& file, std::string preString) noexcept {
            file.WriteField("double", preString + "initialStateAndInput", {12U}, &initialStateAndInput[0U], sizeof(initialStateAndInput));
            file.WriteField("double", preString + "finalPose", {3U}, &finalPose[0U], sizeof(finalPose));
            file.WriteField("double", preString + "originOldToNew", {2U}, &originOldToNew[0U], sizeof(originOldToNew));
            file.WriteField("double", preString + "samplingBoxCenterPose", {3U}, &samplingBoxCenterPose[0U], sizeof(samplingBoxCenterPose));
            file.WriteField("double", preString + "samplingBoxDimension", {2U}, &samplingBoxDimension[0U], sizeof(samplingBoxDimension));
            file.WriteConvexPolygonsField(preString + "staticObstacles", staticObstacles);
        }
};


} /* namespace: mpsv::planner */
