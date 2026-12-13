#include "CameraRecoveryController.h"

#include <Eigen/SVD>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtx/string_cast.hpp>

#include <iostream>


CameraRecoveryController::CameraRecoveryController(
    const std::vector<glm::vec2>& imagePoints,
    const std::vector<glm::vec3>& modelPoints,
    const std::vector<Bone>& bones,
    const glm::mat4& modelToWorld,
    const glm::vec3& rootLocal,
    int imageWidth,
    int imageHeight
)
    : imagePoints_(imagePoints),
      modelPoints_(modelPoints),
      bones_(bones),
      modelToWorld_(modelToWorld),
      rootLocal_(rootLocal),
      imageWidth_(imageWidth),
      imageHeight_(imageHeight)
{}


void CameraRecoveryController::setModelToWorld(
    const glm::mat4& transform
) {
    modelToWorld_ = transform;
}


bool CameraRecoveryController::recoverPnP(
    Camera& camera,
    CameraAnimator& animator,
    float transitionDuration,
    bool useRansac
) {

    glm::mat4 objectToGlView(1.0f);
    glm::vec3 targetObject(0.0f);

    engine_.RecoverCameraPnP(
        imagePoints_,
        modelPoints_,
        imageWidth_,
        imageHeight_,
        camera.fov,
        objectToGlView,
        targetObject,
        useRansac,
        25.0
    );
    glm::mat4 cameraToObject =
        glm::inverse(objectToGlView);
    glm::vec3 cameraPositionObject =
        glm::vec3(cameraToObject[3]);
    glm::vec3 upObject =
        glm::normalize(glm::vec3(cameraToObject[1]));
    Camera destination = camera;
    destination.position =
        glm::vec3(
            modelToWorld_ *
            glm::vec4(cameraPositionObject, 1.0f)
        );
    destination.target =
        glm::vec3(
            modelToWorld_ *
            glm::vec4(targetObject, 1.0f)
        );
    destination.up =
        glm::normalize(glm::mat3(modelToWorld_) * upObject);
    destination.fov = camera.fov;


    std::cout << "PnP destination camera:\n"
              << "Position: "
              << glm::to_string(destination.position) << "\n"
              << "Target: "
              << glm::to_string(destination.target) << "\n";
    animator.start(
      camera,
      destination,
      transitionDuration
    );
    return true;
}


bool CameraRecoveryController::recoverDLT(
    Camera& camera,
    CameraAnimator& animator,
    float transitionDuration
) {

    Eigen::Matrix<double, 3, 4> P =
        engine_.RecoverCameraDLT(
            imagePoints_,
            modelPoints_,
            bones_
        );

    Eigen::JacobiSVD<Eigen::Matrix<double, 3, 4>> svd(
        P,
        Eigen::ComputeFullV
    );

    Eigen::Vector4d C_h =
        svd.matrixV().col(3);

    if (std::abs(C_h(3)) < 1e-12) {
        std::cerr << "DLT: camera center at infinity\n";
        return false;
    }

    Eigen::Vector3d C =
        C_h.head<3>() / C_h(3);

    glm::vec3 cameraPositionObject(
        static_cast<float>(C.x()),
        static_cast<float>(C.y()),
        static_cast<float>(C.z())
    );

    Camera destination = camera;
    destination.position =
        glm::vec3(
            modelToWorld_ *
            glm::vec4(cameraPositionObject, 1.0f)
        );
    destination.target =
        glm::vec3(
            modelToWorld_ *
            glm::vec4(rootLocal_, 1.0f)
        );
    glm::vec3 preferredUp =
        glm::normalize(
            glm::mat3(modelToWorld_) *
            glm::vec3(0.0f, 1.0f, 0.0f)
        );
    glm::vec3 forward =
        glm::normalize(
            destination.target - destination.position
        );

    if (std::abs(glm::dot(forward, preferredUp)) > 0.98f) {
        preferredUp = glm::vec3(0.0f, 0.0f, 1.0f);
    }
    destination.up = preferredUp;
    destination.fov = camera.fov;
    animator.start(
      camera,
      destination,
      transitionDuration
    );
    return true;
}
