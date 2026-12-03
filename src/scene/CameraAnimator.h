#pragma once
#include "Camera.h"
#include <glm/glm.hpp>
#include <glm/gtx/quaternion.hpp>

class CameraAnimator {

public:
  void start(Camera& current, const Camera& destination, float duration);
  void update(Camera& camera, float dt);
  void cancel();
  bool isActive() const;

private:
  bool active = false;
  float elapsed = 0.0f;
  float duration = 1.0f;
  glm::vec3 startPosition{0.0f};
  glm::vec3 endPosition{0.0f};
  glm::quat startRotation{1.0f, 0.0f, 0.0f, 0.0f};
  glm::quat endRotation{1.0f, 0.0f, 0.0f, 0.0f};
  float startFocusDistance = 1.0f;
  float endFocusDistance = 1.0f;
  float startFov = 45.0f;
  float endFov = 45.0f;
  static glm::quat cameraOrientation(
    const glm::vec3& position,
    const glm::vec3& target,
    const glm::vec3& up
  );
};
