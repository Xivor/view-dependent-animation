#include "CameraRecoveryController.h"

#include <Eigen/SVD>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtx/string_cast.hpp>
#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>
#include <cmath>

#include <iostream>


CameraRecoveryController::CameraRecoveryController(const std::vector<glm::vec2>& imagePoints,
                                                   const std::vector<glm::vec3>& modelPoints, const std::vector<Bone>& bones,
                                                   const glm::mat4& modelToWorld, const glm::vec3& rootLocal,
                                                   int imageWidth, int imageHeight
) : imagePoints_(imagePoints),
    modelPoints_(modelPoints),
    bones_(bones),
    modelToWorld_(modelToWorld),
    rootLocal_(rootLocal),
    imageWidth_(imageWidth),
    imageHeight_(imageHeight)
{}


void CameraRecoveryController::setModelToWorld(const glm::mat4& transform) {
  modelToWorld_ = transform;
}


bool CameraRecoveryController::recoverPnP(Camera& camera, CameraAnimator& animator, float transitionDuration, bool useRansac) {
  hasProjectionMatrix_ = true;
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
         projectionMatrix,
         useRansac,
         25.0
       );
       glm::mat4 cameraToObject = glm::inverse(objectToGlView);
       glm::vec3 cameraPositionObject = glm::vec3(cameraToObject[3]);
       glm::vec3 upObject = glm::normalize(glm::vec3(cameraToObject[1]));
       Camera destination = camera;
       destination.position = glm::vec3(modelToWorld_ * glm::vec4(cameraPositionObject, 1.0f));
       destination.target = glm::vec3(modelToWorld_ * glm::vec4(targetObject, 1.0f));
       destination.up = glm::normalize(glm::mat3(modelToWorld_) * upObject); destination.fov = camera.fov;

       std::cout << "PnP destination camera:\n"
                 << "Position: "
                 << glm::to_string(destination.position) << "\n"
                 << "Target: "
                 << glm::to_string(destination.target) << "\n";
       animator.start(camera, destination, transitionDuration);
       return true;
}

bool CameraRecoveryController::recoverDLT(Camera& camera, CameraAnimator& animator, float transitionDuration, bool useFoundIntrinsics) {
  hasProjectionMatrix_ = false;
  if (imagePoints_.size() != modelPoints_.size() || imagePoints_.size() < 6 || imageWidth_ <= 0 || imageHeight_ <= 0) {
    std::cerr << "DLT: invalid input data\n";
    return false;
  }
  projectionMatrix = engine_.RecoverCameraDLT(imagePoints_, modelPoints_, bones_);
  cv::Mat Pcv(3, 4, CV_64F);
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 4; ++col) {
      Pcv.at<double>(row, col) = projectionMatrix(row, col);
    }
  }
  cv::Mat Kcv;
  cv::Mat Rcv;
  cv::Mat cameraCenterHomogeneous;

  try {
    cv::decomposeProjectionMatrix(Pcv, Kcv, Rcv, cameraCenterHomogeneous);
  }
  catch (const cv::Exception& e) {
    std::cerr << "DLT decomposition failed: " << e.what() << '\n';
    return false;
  }
  if (Kcv.empty() || Rcv.empty() || cameraCenterHomogeneous.empty()) {
    std::cerr << "DLT: decomposition returned empty matrices\n";
    return false;
  }
  double k22 = Kcv.at<double>(2, 2);
  if (!std::isfinite(k22) || std::abs(k22) < 1e-12) {
    std::cerr << "DLT: invalid intrinsic matrix\n";
    return false;
  }
  Kcv /= k22;

  Eigen::Matrix3d K;
  Eigen::Matrix3d R;
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      K(row, col) = Kcv.at<double>(row, col);
      R(row, col) = Rcv.at<double>(row, col);
    }
  }
  Eigen::Matrix3d S = Eigen::Matrix3d::Identity();
  if (K(0, 0) < 0.0 && K(1, 1) < 0.0) {
    S(0, 0) = -1.0;
    S(1, 1) = -1.0;
    K = K * S;
    R = S * R;
  }

  double fx = Kcv.at<double>(0, 0);
  double fy = Kcv.at<double>(1, 1);
  double skew = Kcv.at<double>(0, 1);
  double cx = Kcv.at<double>(0, 2);
  double cy = Kcv.at<double>(1, 2);

  if (!std::isfinite(fx) || !std::isfinite(fy) ||
      !std::isfinite(skew) || !std::isfinite(cx) ||
      !std::isfinite(cy) || fx <= 0.0 || fy <= 0.0) {
    // std::cerr << "DLT: invalid recovered intrinsics\n";
    // return false;
  }

  double cameraW = cameraCenterHomogeneous.at<double>(3, 0);
  if (!std::isfinite(cameraW) ||
      std::abs(cameraW) < 1e-12) {
    std::cerr << "DLT: camera center at infinity\n";
    return false;
  }
  Eigen::Vector3d C(
    cameraCenterHomogeneous.at<double>(0, 0) / cameraW,
    cameraCenterHomogeneous.at<double>(1, 0) / cameraW,
    cameraCenterHomogeneous.at<double>(2, 0) / cameraW
  );

  // OpenCV camera convention:
  // X = right
  // Y = down
  // Z = forward
  Eigen::Vector3d forwardObject = R.transpose() * Eigen::Vector3d(0, 0, 1);
  Eigen::Vector3d upObject = R.transpose() * Eigen::Vector3d(0, -1, 0);
  forwardObject.normalize();
  upObject.normalize();

  glm::vec3 cameraPositionObject(
    static_cast<float>(C.x()),
    static_cast<float>(C.y()),
    static_cast<float>(C.z())
  );
  glm::vec3 forwardObjectGL(
    static_cast<float>(forwardObject.x()),
    static_cast<float>(forwardObject.y()),
    static_cast<float>(forwardObject.z())
  );
  glm::vec3 upObjectGL(
    static_cast<float>(upObject.x()),
    static_cast<float>(upObject.y()),
    static_cast<float>(upObject.z())
  );

  // camera was recovered in model basis
  glm::mat3 modelLinear(modelToWorld_);
  glm::vec3 cameraPositionWorld = glm::vec3(modelToWorld_ * glm::vec4(cameraPositionObject, 1.0f));
  glm::vec3 forwardWorld = glm::normalize(modelLinear * forwardObjectGL);
  glm::vec3 upWorld = glm::normalize(modelLinear * upObjectGL);
  Camera destination = camera;
  destination.position = cameraPositionWorld;
  if (useFoundIntrinsics) {
    // Use the orientation recovered from DLT.
    glm::vec3 forwardWorld = glm::normalize(modelLinear * forwardObjectGL);
    glm::vec3 upWorld = glm::normalize(modelLinear * upObjectGL);
    destination.target = cameraPositionWorld + forwardWorld;
    destination.up = upWorld;
  }
  else {
    // look at the model's root joint.
    glm::vec3 rootWorld = glm::vec3(modelToWorld_ * glm::vec4(rootLocal_, 1.0f));
    destination.target = rootWorld;
    // Use the model's local up direction.
    destination.up = glm::normalize(modelLinear * glm::vec3(0.0f, 1.0f, 0.0f));
  }

  CameraIntrinsics intrinsics;

  intrinsics.fx = static_cast<float>(fx);
  intrinsics.fy = static_cast<float>(fy);
  intrinsics.skew = static_cast<float>(skew);
  intrinsics.cx = static_cast<float>(cx);
  intrinsics.cy = static_cast<float>(cy);

  intrinsics.imageWidth = imageWidth_;
  intrinsics.imageHeight = imageHeight_;

  destination.setRecoveredIntrinsics(intrinsics, useFoundIntrinsics);

  animator.start(camera, destination, transitionDuration);
  camera.setRecoveredIntrinsics(intrinsics, useFoundIntrinsics);

  hasProjectionMatrix_ = true;
  std::cout << "\n===== DLT CAMERA RECOVERY =====\n";
  std::cout << "Intrinsic matrix:\n" << K << '\n';
  std::cout << "Rotation matrix:\n" << R << '\n';
  std::cout << "Camera center:\n" << glm::to_string(cameraPositionWorld) << '\n';
  std::cout << "Vertical FOV: " << 2.0 * std::atan(imageHeight_ / (2.0 * fy)) * 180.0 / CV_PI << " degrees\n";
  std::cout << "===============================\n";

  double minX = std::numeric_limits<double>::max();
  double maxX = std::numeric_limits<double>::lowest();
  double minY = std::numeric_limits<double>::max();
  double maxY = std::numeric_limits<double>::lowest();

  for (const auto& p : imagePoints_) {
    minX = std::min(minX, double(p.x));
    maxX = std::max(maxX, double(p.x));
    minY = std::min(minY, double(p.y));
    maxY = std::max(maxY, double(p.y));
  }

  std::cout << "Image point range X: " << minX << " to " << maxX << '\n';
  std::cout << "Image point range Y: " << minY << " to " << maxY << '\n';
  return true;
}

void CameraRecoveryController::setInputData(const std::vector<glm::vec2>& imagePoints, const std::vector<glm::vec3>& modelPoints, const std::vector<Bone>& bones) {
    imagePoints_ = imagePoints;
    modelPoints_ = modelPoints;
    bones_ = bones;
}
