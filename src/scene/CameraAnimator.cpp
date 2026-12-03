#include "CameraAnimator.h"
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cmath>


glm::quat CameraAnimator::cameraOrientation(const glm::vec3& position, const glm::vec3& target, const glm::vec3& up) {
    glm::mat4 view = glm::lookAt(position, target, up);
    glm::mat4 cameraToWorld = glm::inverse(view);
    return glm::normalize(glm::quat_cast(glm::mat3(cameraToWorld)));
}

void CameraAnimator::start(Camera& current, const Camera& destination, float transitionDuration) {
    const float epsilon = 1e-6f;

    if (glm::length(current.target - current.position) < epsilon ||
        glm::length(destination.target - destination.position) < epsilon ||
        glm::length(glm::cross(
            destination.target - destination.position,
            destination.up
        )) < epsilon) {
        return;
    }

    elapsed = 0.0f;
    duration = std::max(transitionDuration, 0.0f);

    startPosition = current.position;
    endPosition = destination.position;

    startRotation = cameraOrientation(
        current.position,
        current.target,
        current.up
    );

    endRotation = cameraOrientation(
        destination.position,
        destination.target,
        destination.up
    );

    // Quaternions q and -q represent the same rotation.
    // Choose the same hemisphere to interpolate along the shorter path.
    if (glm::dot(startRotation, endRotation) < 0.0f) {
        endRotation = -endRotation;
    }

    startFocusDistance =
        glm::length(current.target - current.position);

    endFocusDistance =
        glm::length(destination.target - destination.position);

    startFov = current.fov;
    endFov = destination.fov;

    active = true;

    // A zero-duration transition should immediately complete.
    if (duration <= epsilon) {
        update(current, 0.0f);
    }
}

void CameraAnimator::update(Camera& camera, float dt) {
    if (!active)
        return;

    elapsed += std::max(dt, 0.0f);

    float alpha = glm::clamp(elapsed / duration, 0.0f, 1.0f);

    // smooth acceleration and deceleration
    float easedAlpha =
        alpha * alpha * (3.0f - 2.0f * alpha);
    camera.position =
        glm::mix(startPosition, endPosition, easedAlpha);
    glm::quat rotation =
        glm::normalize(
            glm::slerp(startRotation, endRotation, easedAlpha)
        );
    glm::vec3 forward =
        rotation * glm::vec3(0.0f, 0.0f, -1.0f);
    glm::vec3 up =
        rotation * glm::vec3(0.0f, 1.0f, 0.0f);
    camera.up = glm::normalize(up);
    float focusDistance =
        glm::mix(startFocusDistance, endFocusDistance, easedAlpha);
    camera.target =
        camera.position + forward * focusDistance;
    camera.fov =
        glm::mix(startFov, endFov, easedAlpha);

    if (alpha >= 1.0f) {
        camera.position = endPosition;
        camera.up = glm::normalize(
            rotation * glm::vec3(0.0f, 1.0f, 0.0f)
        );
        camera.target =
            camera.position +
            glm::normalize(
                rotation * glm::vec3(0.0f, 0.0f, -1.0f)
            ) * endFocusDistance;
        camera.fov = endFov;
        active = false;
    }
}

void CameraAnimator::cancel() {
    active = false;
}

bool CameraAnimator::isActive() const {
    return active;
}
