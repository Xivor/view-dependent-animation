#include "scene/Camera.h"
#include <glm/gtc/matrix_transform.hpp>


void Camera::setRecoveredIntrinsics(const CameraIntrinsics& intrinsics, bool enable) {
  recoveredIntrinsics = intrinsics;
  hasRecoveredIntrinsics = true;
  useRecoveredIntrinsics = enable;
}

glm::mat4 Camera::view() const {
  return glm::lookAt(position, target, up);
}

glm::mat4 Camera::projection(float aspect) const {
  // return glm::perspective(glm::radians(fov), aspect, nearPlane, farPlane);
  if (!hasRecoveredIntrinsics || !useRecoveredIntrinsics) {
    return glm::perspective(
      glm::radians(fov),
      aspect,
      nearPlane,
      farPlane
    );
  }

  const CameraIntrinsics& K = recoveredIntrinsics;
  const float W = static_cast<float>(K.imageWidth);
  const float H = static_cast<float>(K.imageHeight);

  if (aspect <= 0.0f || W <= 0.0f || H <= 0.0f || K.fx <= 0.0f || K.fy <= 0.0f) {
    return glm::perspective(
      glm::radians(fov),
      aspect,
      nearPlane,
      farPlane
    );
  }

  const float scale = std::min(aspect / W, 1.0f / H);
  const float displayedWidth = W * scale;
  const float displayedHeight = H * scale;
  const float offsetX = (aspect - displayedWidth) * 0.5f;
  const float offsetY = (1.0f - displayedHeight) * 0.5f;

  const float fx = K.fx * scale;
  const float fy = K.fy * scale;
  const float skew = K.skew * scale;
  const float cx = offsetX + K.cx * scale;
  const float cy = offsetY + K.cy * scale;

  glm::mat4 P(0.0f);
  P[0][0] = 2.0f * fx / aspect;
  P[1][0] = -2.0f * skew / aspect;
  P[2][0] = 1.0f - 2.0f * cx / aspect;
  P[1][1] = 2.0f * fy;
  P[2][1] = 2.0f * cy - 1.0f;
  P[2][2] = -(farPlane + nearPlane) / (farPlane - nearPlane);
  P[3][2] = -(2.0f * farPlane * nearPlane) / (farPlane - nearPlane);
  P[2][3] = -1.0f;
  return P;
}
