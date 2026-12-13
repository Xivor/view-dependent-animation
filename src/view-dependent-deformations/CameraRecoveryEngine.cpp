#include "CameraRecoveryEngine.h"
#include <iostream>
#include <glm/ext/matrix_transform.hpp>
#include <cmath>
#include <numeric>
#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>
#include <glm/gtx/string_cast.hpp>

Eigen::Vector2d toEigen(const glm::vec2& v) {
    return Eigen::Vector2d(
        static_cast<double>(v.x),
        static_cast<double>(v.y)
    );
}

Eigen::Vector3d toEigen(const glm::vec3& v) {
    return Eigen::Vector3d(
        static_cast<double>(v.x),
        static_cast<double>(v.y),
        static_cast<double>(v.z)
    );
}

template <typename T> T average(std::vector<T> v) {
  if (v.empty()) return T{};
  return std::reduce(v.cbegin(), v.cend(), T{}) / static_cast<float>(v.size());
}

Eigen::Matrix<double, 3, 4> solveDLT(const std::vector<Eigen::Vector2d> normImagePoints, const std::vector<Eigen::Vector3d> normModelPoints, const std::vector<Bone> bones) {
    const int n = static_cast<int>(normImagePoints.size());
    std::vector<Eigen::Matrix<double, 1, 12>> boneRows;
    for (const auto& bone : bones) {

        const int r = bone.r;
        const int t = bone.t;

        if (r < 0 || t < 0 ||
            r >= n || t >= n) {
            continue;
        }

        if (bone.w <= 0.0)
            continue;
        Eigen::Vector3d xr(
            normImagePoints[r].x(),
            normImagePoints[r].y(),
            1.0
        );

        Eigen::Vector3d xt(
            normImagePoints[t].x(),
            normImagePoints[t].y(),
            1.0
        );
        Eigen::Vector3d l = xr.cross(xt);
        double lineNorm = std::hypot(l(0), l(1));
        if (lineNorm < 1e-10)
            continue;
        l /= lineNorm;

        Eigen::Vector3d D = normModelPoints[t] - normModelPoints[r];
        double boneLength = D.norm();
        if (boneLength < 1e-10)
            continue;
        D /= boneLength;
        Eigen::Matrix<double, 1, 12> boneRow;
        boneRow <<
            l(0) * D(0), l(0) * D(1), l(0) * D(2), 0.0,
            l(1) * D(0), l(1) * D(1), l(1) * D(2), 0.0,
            l(2) * D(0), l(2) * D(1), l(2) * D(2), 0.0;

        boneRow *= bone.w;
        boneRows.push_back(boneRow);
    }
    const int numBones = static_cast<int>(boneRows.size());
    Eigen::MatrixXd A(2 * n + numBones, 12);
    A.setZero();
    for (int i = 0; i < n; i++) {
        double X = normModelPoints[i].x();
        double Y = normModelPoints[i].y();
        double Z = normModelPoints[i].z();
        double x = normImagePoints[i].x();
        double y = normImagePoints[i].y();

        // y constraint
        A.row(2 * i) <<
            0, 0, 0, 0,
            -X, -Y, -Z, -1,
            y * X, y * Y, y * Z, y;

        // x constraint
        A.row(2 * i + 1) <<
            X, Y, Z, 1,
            0, 0, 0, 0,
            -x * X, -x * Y, -x * Z, -x;
    }
    for (int i = 0; i < numBones; i++) {
        A.row(2 * n + i) = boneRows[i];
    }

    Eigen::JacobiSVD<Eigen::MatrixXd> svd(
        A, Eigen::ComputeFullV
    );
    Eigen::VectorXd h = svd.matrixV().col(11);
    return Eigen::Map<
        const Eigen::Matrix<double, 3, 4, Eigen::RowMajor>
    >(h.data());
}

// CLASS FUNCTIONS
CameraRecoveryEngine::CameraRecoveryEngine() {}

CameraRecoveryEngine::~CameraRecoveryEngine() {}

Eigen::Matrix<double, 3, 4> CameraRecoveryEngine::RecoverCameraDLT(const std::vector<glm::vec2> imagePoints, const std::vector<glm::vec3> modelPoints, const std::vector<Bone> bones) {
  // 1. normalize 2d and 3d points
  glm::vec2 centroid2d = average(imagePoints);
       std::vector<glm::vec2> normImagePoints;
       float averageDist = 0.0f;
       for (auto &point : imagePoints) {
         glm::vec2 normPoint = point - centroid2d;
         averageDist += normPoint.length();
         normImagePoints.push_back(normPoint);
       }
       averageDist /= imagePoints.size();
       float scale = std::sqrt(2.0f) / averageDist;
       for (auto &point : normImagePoints) {
         point *= scale;
       }
       Eigen::Matrix3d T2d_inv = Eigen::Matrix3d::Identity();
       T2d_inv(0, 0) = 1.0 / scale;
       T2d_inv(1, 1) = 1.0 / scale;
       T2d_inv(0, 2) = centroid2d.x;
       T2d_inv(1, 2) = centroid2d.y;

       glm::vec3 centroid3d = average(modelPoints);
       std::vector<glm::vec3> normModelPoints;
       averageDist = 0;
       for (auto &point : modelPoints) {
         glm::vec3 normPoint = point - centroid3d;
         averageDist += normPoint.length();
         normModelPoints.push_back(normPoint);
       }
       averageDist /= modelPoints.size();
       scale = std::sqrt(3.0f) / averageDist;
       for (auto &point : normModelPoints) {
         point *= scale;
       }
       Eigen::Matrix4d T3d = Eigen::Matrix4d::Identity();
       T3d(0, 0) = scale;
       T3d(1, 1) = scale;
       T3d(2, 2) = scale;
       T3d(0, 3) = -scale * centroid3d.x;
       T3d(1, 3) = -scale * centroid3d.y;
       T3d(2, 3) = -scale * centroid3d.z;

       std::vector<Eigen::Vector2d> normImagePointsEigen;
       std::vector<Eigen::Vector3d> normModelPointsEigen;

       for (const auto& p : normImagePoints) {
         normImagePointsEigen.push_back(toEigen(p));
       }
       for (const auto& p : normModelPoints) {
         normModelPointsEigen.push_back(toEigen(p));
       }

       // 2. for each point correspondence: calculate a matrix A_i for then to put them all in a 2n x 3 matrix A
       // 3. take svd of A, and smallest value is least square solution for P'
       Eigen::Matrix<double, 3, 4> P_transformed = solveDLT(normImagePointsEigen, normModelPointsEigen, bones);

       // 4. P = T^-1P'U
       Eigen::Matrix<double, 3, 4> P = T2d_inv * P_transformed * T3d;
       // glm::mat3x4 P_glm;
       // for (int col = 0; col < 3; ++col) {
       //   for (int row = 0; row < 4; ++row) {
       //     P_glm[col][row] = static_cast<float>(P(row, col));
       //   }
       // }
       // DEBUG
       double squaredError = 0.0;

       for (size_t i = 0; i < modelPoints.size(); ++i) {
         Eigen::Vector4d X(
           modelPoints[i].x,
           modelPoints[i].y,
           modelPoints[i].z,
           1.0
         );

         Eigen::Vector3d projected = P * X;

         if (std::abs(projected(2)) < 1e-10)
           continue;

         double x = projected(0) / projected(2);
         double y = projected(1) / projected(2);

         double dx = x - imagePoints[i].x;
         double dy = y - imagePoints[i].y;

         squaredError += dx * dx + dy * dy;
       }

       double rmse = std::sqrt(
         squaredError / modelPoints.size()
       );

       std::cout << "Reprojection RMSE: " << rmse << " pixels\n";

       return P;

}

void CameraRecoveryEngine::RecoverCameraPnP( const std::vector<glm::vec2> imagePoints,
                                             const std::vector<glm::vec3> modelPoints,
                                             int imageW,
                                             int imageH, double fovY, glm::mat4 &view,
                                             glm::vec3 &target,
                                             bool useRansac,
                                             double ransacThreshold) {
  if (imagePoints.size() != modelPoints.size()) {
    std::cerr << "PnP: point count mismatch\n";
    return;
  }
  if (imagePoints.size() < 4) {
    std::cerr << "PnP: at least four points required\n";
    return;
  }

    if (imageW <= 0 || imageH <= 0 ||
        fovY <= 0.0 || fovY >= 180.0) {
        std::cerr << "PnP: invalid camera parameters\n";
        return;
    }

    double fy =
        imageH / (2.0 * std::tan(
            fovY * CV_PI / 360.0
        ));

    double fx = fy;

    double cx = imageW * 0.5;
    double cy = imageH * 0.5;

    cv::Mat K = (cv::Mat_<double>({3, 3},
                                  {fx, 0.0, cx,
                                 0.0, fy, cy,
                                 0.0, 0.0, 1.0}
                 )
    );
    cv::Mat distCoeffs = cv::Mat::zeros(5, 1, CV_64F);

    std::vector<cv::Point3d> objectPoints;
    std::vector<cv::Point2d> imagePointsCV;

    objectPoints.reserve(modelPoints.size());
    imagePointsCV.reserve(imagePoints.size());

    for (const auto& p : modelPoints) {
        objectPoints.emplace_back(
            p.x, p.y, p.z
        );
    }
    for (const auto& p : imagePoints) {
        imagePointsCV.emplace_back(
            p.x, p.y
        );
    }

    cv::Mat rvec;
    cv::Mat tvec;
    bool success = false;
    std::vector<int> inlierIndices;

    if (useRansac) {
        cv::Mat inliers;
        success = cv::solvePnPRansac(
            objectPoints,
            imagePointsCV,
            K,
            distCoeffs,
            rvec,
            tvec,
            false,
            300,                         // iterations
            static_cast<float>(ransacThreshold),
            0.99,                         // confidence
            inliers,
            cv::SOLVEPNP_EPNP
        );

        if (!success || inliers.total() < 4) {
            std::cerr << "PnP RANSAC failed\n";
            return;
        }
        cv::Mat flatInliers = inliers.reshape(1, 1);
        for (int i = 0; i < static_cast<int>(flatInliers.total()); ++i) {
            inlierIndices.push_back(
                flatInliers.at<int>(0, i)
            );
        }
    }
    else {
        success = cv::solvePnP(
            objectPoints,
            imagePointsCV,
            K,
            distCoeffs,
            rvec,
            tvec,
            false,
            cv::SOLVEPNP_EPNP
        );

        if (!success) {
            std::cerr << "PnP failed\n";
            return;
        }
        for (int i = 0; i < static_cast<int>(modelPoints.size()); ++i) {
            inlierIndices.push_back(i);
        }
    }


    // -----------------------------------------
    // 5. Refine pose with Levenberg-Marquardt
    // -----------------------------------------

    // std::vector<cv::Point3d> inlierObjectPoints;
    // std::vector<cv::Point2d> inlierImagePoints;

    // for (int index : inlierIndices) {
    //     inlierObjectPoints.push_back(objectPoints[index]);
    //     inlierImagePoints.push_back(imagePointsCV[index]);
    // }

    // cv::solvePnPRefineLM(
    //     inlierObjectPoints,
    //     inlierImagePoints,
    //     K,
    //     distCoeffs,
    //     rvec,
    //     tvec,
    //     cv::TermCriteria(
    //         cv::TermCriteria::COUNT + cv::TermCriteria::EPS,
    //         50,
    //         1e-9
    //     )
    // );


    // -----------------------------------------
    // 6. Convert rotation vector to rotation matrix
    // -----------------------------------------

    cv::Mat Rcv;

    cv::Rodrigues(rvec, Rcv);

    Eigen::Matrix3d R;

    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            R(row, col) = Rcv.at<double>(row, col);
        }
    }

    Eigen::Vector3d t(
        tvec.at<double>(0, 0),
        tvec.at<double>(1, 0),
        tvec.at<double>(2, 0)
    );


    // X_camera = R * X_object + t

    // Camera center in object/model coordinates
    Eigen::Vector3d cameraCenter =
        -R.transpose() * t;

    // Camera looks along positive Z in OpenCV coordinates
    Eigen::Vector3d cameraForward(0.0, 0.0, 1.0);

    Eigen::Vector3d viewDirection =
        R.transpose() * cameraForward;

    viewDirection.normalize();

    // OpenCV image Y points downwards.
    // Camera up therefore corresponds to negative Y.
    Eigen::Vector3d cameraUp(0.0, -1.0, 0.0);

    Eigen::Vector3d upDirection =
      R.transpose() * cameraUp;

    upDirection.normalize();


// -----------------------------------------
// 8. Convert OpenCV extrinsics to GLM view
// -----------------------------------------

// Construct object/model -> OpenCV camera transform
    glm::mat4 objectToCv(1.0f);

    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        objectToCv[col][row] =
          static_cast<float>(R(row, col));
      }
    }

    objectToCv[3] = glm::vec4(
      static_cast<float>(t.x()),
      static_cast<float>(t.y()),
      static_cast<float>(t.z()),
      1.0f
    );

// OpenCV camera -> OpenGL camera coordinate conversion
    glm::mat4 cvToGl(1.0f);

    cvToGl[1][1] = -1.0f;
    cvToGl[2][2] = -1.0f;

// Final view matrix:
// model coordinates -> OpenGL camera coordinates
    view = cvToGl * objectToCv;


// -----------------------------------------
// 9. Recover camera position and target
// -----------------------------------------

// Invert view to obtain camera -> model transform
    glm::mat4 cameraToObject = glm::inverse(view);

// Translation column contains camera position
    glm::vec3 cameraCenterObject =
      glm::vec3(cameraToObject[3]);

// OpenGL camera looks along negative Z.
// The third column points backward, so negate it.
    glm::vec3 forwardObject =
      -glm::normalize(glm::vec3(cameraToObject[2]));

// One unit in front of camera
    target = cameraCenterObject + forwardObject;


// -----------------------------------------
// 10. Check positive depths
// -----------------------------------------

    int positiveDepthCount = 0;

    for (int index : inlierIndices) {

      Eigen::Vector3d X(
        modelPoints[index].x,
        modelPoints[index].y,
        modelPoints[index].z
      );

      double depth = (R * X + t).z();

      if (depth > 1e-8)
        positiveDepthCount++;
    }


// -----------------------------------------
// 11. Calculate reprojection RMSE
// -----------------------------------------

    std::vector<cv::Point2d> projectedPoints;

    cv::projectPoints(
      objectPoints,
      rvec,
      tvec,
      K,
      distCoeffs,
      projectedPoints
    );

    double squaredErrorAll = 0.0;
    double squaredErrorInliers = 0.0;

    for (std::size_t i = 0; i < projectedPoints.size(); ++i) {

      double dx = projectedPoints[i].x - imagePointsCV[i].x;
      double dy = projectedPoints[i].y - imagePointsCV[i].y;

      squaredErrorAll += dx * dx + dy * dy;
    }

    for (int index : inlierIndices) {

      double dx =
        projectedPoints[index].x - imagePointsCV[index].x;

      double dy =
        projectedPoints[index].y - imagePointsCV[index].y;

      squaredErrorInliers += dx * dx + dy * dy;
    }


// -----------------------------------------
// 12. Print results
// -----------------------------------------

    std::cout << "\n===== PnP CAMERA RECOVERY =====\n";

    std::cout << "Intrinsic matrix K:\n" << K << std::endl;

    std::cout << "Camera view matrix:\n" << glm::to_string(view) << std::endl;

    std::cout << "Camera position (model space): "
              << glm::to_string(cameraCenterObject) << std::endl;

    std::cout << "Camera target (model space): "
              << glm::to_string(target) << std::endl;

    std::cout << "Reprojection RMSE: "
              << std::sqrt(
                squaredErrorAll / projectedPoints.size()
              ) << " pixels" << std::endl;

    std::cout << "Inlier RMSE: "
              << std::sqrt(
                squaredErrorInliers / inlierIndices.size()
              ) << " pixels" << std::endl;

    std::cout << "Positive depth inliers: "
              << positiveDepthCount << "/"
              << inlierIndices.size() << std::endl;

    std::cout << "===============================\n";
}
