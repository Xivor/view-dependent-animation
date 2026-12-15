/**
 * @file Camera.h
 * @brief Perspective camera producing view and projection matrices.
 */
#pragma once
#include <glm/glm.hpp>
#include <vector>

struct CameraImageProjection {
    glm::mat4 viewMatrix{1.f};
    glm::mat4 projectionMatrix{1.f};
    glm::ivec2 framebufferSize{0};
    glm::ivec2 cropOrigin{0};
    glm::ivec2 imageSize{512};
    glm::vec3 target{0.f};
    std::vector<float> depthValues;

    /**
     * @brief Unprojects a top-left-origin image pixel to its visible world-space surface point.
     * @param pixel Pixel coordinates in the captured image, from (0, 0) to (511, 511).
     */
    glm::vec3 backToSpace(const glm::vec2& pixel) const;
    glm::vec3 closestProjection(const glm::vec2& pixel, const glm::vec3& worldPoint) const;
};

struct CameraIntrinsics {
  float fx = 0.0f;
  float fy = 0.0f;
  float skew = 0.0f;

  float cx = 0.0f;
  float cy = 0.0f;

  int imageWidth = 0;
  int imageHeight = 0;
};

/**
 * @brief A perspective camera defined by position, target, and field of view.
 */
struct Camera {
    glm::vec3 position  {0.f, 1.f, 5.f};
    glm::vec3 target    {0.f, 0.f, 0.f};
    glm::vec3 up        {0.f, 1.f, 0.f};
    float     fov       = 10.f;  ///< Vertical field of view in degrees, for a viewport of referenceHeightPx pixels.
    /// Height (pixels) at which `fov` is defined: the 2D drawing / screenshot crop height.
    float     referenceHeightPx = 512.f;
    /// Current framebuffer height in pixels (set every frame). 0 = unknown -> `fov` is applied to the full viewport.
    float     viewportHeightPx  = 0.f;
    float     nearPlane = 0.1f;
    float     farPlane  = 100.f; //100.f
    /// NDC position of the principal point (0,0 = centred). Used to match a recovered camera's intrinsics.
    glm::vec2 principalPointNdc{0.f};

  CameraIntrinsics recoveredIntrinsics;

  bool hasRecoveredIntrinsics = false;
  bool useRecoveredIntrinsics = false;

  void setRecoveredIntrinsics(
    const CameraIntrinsics& intrinsics,
    bool enable = true
  );

  void clearRecoveredIntrinsics() {
    useRecoveredIntrinsics = false;
  }


  /**
   * @brief Computes the view matrix (world → camera space).
   * @return Column-major view matrix.
   */
  glm::mat4 view() const;

    /**
     * @brief Computes the projection matrix (camera → clip space).
     * @param aspect Viewport width / height.
     * @return Column-major perspective projection matrix.
     */
    glm::mat4 projection(float aspect) const;

    /**
     * @brief Vertical FOV (degrees) actually used for the current viewport.
     *
     * `fov` describes the camera for a referenceHeightPx-tall image. The focal length in pixels,
     * f = referenceHeightPx / (2 tan(fov/2)), is kept constant, so a taller/shorter window just
     * shows more/less of the scene around the same 512x512 central crop, without zooming.
     */
    float effectiveFov() const;
};
