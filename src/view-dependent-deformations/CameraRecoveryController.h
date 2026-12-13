#pragma once

#include "CameraRecoveryEngine.h"
#include "scene/CameraAnimator.h"

#include <vector>

class CameraRecoveryController {

public:

    CameraRecoveryController(
        const std::vector<glm::vec2>& imagePoints,
        const std::vector<glm::vec3>& modelPoints,
        const std::vector<Bone>& bones,
        const glm::mat4& modelToWorld,
        const glm::vec3& rootLocal,
        int imageWidth,
        int imageHeight
    );

    bool recoverPnP(
        Camera& camera,
        CameraAnimator& animator,
        float transitionDuration,
        bool useRansac = false
    );

    bool recoverDLT(
        Camera& camera,
        CameraAnimator& animator,
        float transitionDuration
    );

    void setModelToWorld(const glm::mat4& transform);

private:

    CameraRecoveryEngine engine_;

    std::vector<glm::vec2> imagePoints_;
    std::vector<glm::vec3> modelPoints_;
    std::vector<Bone> bones_;

    glm::mat4 modelToWorld_{1.0f};
    glm::vec3 rootLocal_{0.0f};

    int imageWidth_;
    int imageHeight_;
};
