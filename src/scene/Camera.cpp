#include "scene/Camera.h"
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/matrix_inverse.hpp>
#include <cmath>

glm::vec3 CameraImageProjection::backToSpace(const glm::vec2& pixel) const {
    if (framebufferSize.x <= 0 || framebufferSize.y <= 0 ||
        imageSize.x <= 0 || imageSize.y <= 0 ||
        pixel.x < 0.f || pixel.y < 0.f ||
        pixel.x >= imageSize.x || pixel.y >= imageSize.y ||
        depthValues.size() != static_cast<size_t>(imageSize.x * imageSize.y)) {
        return target;
    }

    const int pixelX = static_cast<int>(pixel.x);
    const int pixelY = static_cast<int>(pixel.y);
    const size_t depthIndex = static_cast<size_t>(imageSize.y - 1 - pixelY) * imageSize.x + pixelX;
    const float depth = depthValues[depthIndex];
    const float framebufferX = cropOrigin.x + pixel.x + 0.5f;
    const float framebufferY = cropOrigin.y + imageSize.y - pixel.y - 0.5f;
    const float ndcX = 2.f * framebufferX / framebufferSize.x - 1.f;
    const float ndcY = 2.f * framebufferY / framebufferSize.y - 1.f;
    const float ndcZ = 2.f * depth - 1.f;
    const glm::mat4 inverseViewProjection = glm::inverse(projectionMatrix * viewMatrix);

    glm::vec4 worldPoint = inverseViewProjection * glm::vec4(ndcX, ndcY, ndcZ, 1.f);
    if (std::abs(worldPoint.w) < 1e-6f) return target;
    return glm::vec3(worldPoint / worldPoint.w);
}

glm::vec3 CameraImageProjection::closestProjection(const glm::vec2& pixel, const glm::vec3& worldPoint) const {
    if (framebufferSize.x <= 0 || framebufferSize.y <= 0) return worldPoint;

    // Same pixel -> NDC mapping as backToSpace (top-left image origin, crop inside the framebuffer).
    const float framebufferX = cropOrigin.x + pixel.x + 0.5f;
    const float framebufferY = cropOrigin.y + imageSize.y - pixel.y - 0.5f;
    const float ndcX = 2.f * framebufferX / framebufferSize.x - 1.f;
    const float ndcY = 2.f * framebufferY / framebufferSize.y - 1.f;

    // The pixel is a point on the image plane, not in world space: unproject it through the camera.
    // The points at NDC depth -1 and +1 lie on the same viewing ray (which passes through the camera center).
    const glm::mat4 inverseViewProjection = glm::inverse(projectionMatrix * viewMatrix);
    const glm::vec4 nearH = inverseViewProjection * glm::vec4(ndcX, ndcY, -1.f, 1.f);
    const glm::vec4 farH  = inverseViewProjection * glm::vec4(ndcX, ndcY,  1.f, 1.f);
    if (std::abs(nearH.w) < 1e-6f || std::abs(farH.w) < 1e-6f) return worldPoint;

    const glm::vec3 cameraCenter = glm::vec3(glm::inverse(viewMatrix) * glm::vec4(0.f, 0.f, 0.f, 1.f));
    const glm::vec3 rayDirection = glm::normalize(glm::vec3(farH) / farH.w - glm::vec3(nearH) / nearH.w);

    // Point of the ray closest to worldPoint (same depth along the ray as worldPoint).
    return cameraCenter + rayDirection * glm::dot(worldPoint - cameraCenter, rayDirection);
}


void Camera::setRecoveredIntrinsics(const CameraIntrinsics& intrinsics, bool enable) {
  recoveredIntrinsics = intrinsics;
  hasRecoveredIntrinsics = true;
  useRecoveredIntrinsics = enable;
}

glm::mat4 Camera::view() const {
  return glm::lookAt(position, target, up);
}

float Camera::effectiveFov() const {
    if (viewportHeightPx <= 0.f || referenceHeightPx <= 0.f) return fov;
    const float t = std::tan(glm::radians(fov) * 0.5f) * (viewportHeightPx / referenceHeightPx);
    return glm::degrees(2.f * std::atan(t));
}

glm::mat4 Camera::projection(float aspect) const {
  // return glm::perspective(glm::radians(fov), aspect, nearPlane, farPlane);
  if (!hasRecoveredIntrinsics || !useRecoveredIntrinsics) {
    return glm::perspective(
      glm::radians(effectiveFov()),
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
      glm::radians(effectiveFov()),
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
    // glm::mat4 p = glm::perspective(glm::radians(fov), aspect, nearPlane, farPlane);
    // p[2][0] = -principalPointNdc.x;   // off-centre principal point (no-op when it is (0, 0))
    // p[2][1] = -principalPointNdc.y;
    // return p;
}
