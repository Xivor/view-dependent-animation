#pragma once
// Camera pose from 2D-3D correspondences with FIXED intrinsics (pinhole, square pixels, zero skew,
// principal point given). Only the 6 pose parameters are estimated, so the result is a normal,
// undistorted camera that aligns the mesh with the drawing as well as such a camera can,
// instead of a camera whose focal length / perspective is bent to reproduce the drawing's distortion.
//
// Steps: (1) linear DLT on normalised image coordinates for an initial pose,
//        (2) Levenberg-Marquardt on the pixel reprojection error.

#include <Eigen/Dense>
#include <glm/glm.hpp>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "CameraDecomposition.h"   // RecoveredCamera

// modelPts: 3D points in model space; imagePts: matching pixels (same size/units as focalPx, cx, cy).
// Returns K (the fixed intrinsics), R (rows = camera x/right, y/down, z/forward axes in model space) and the
// camera centre C in model space. rmsPixels (optional) receives the final reprojection RMS error.
inline RecoveredCamera fitCameraFixedIntrinsics(const std::vector<glm::vec3>& modelPts,
                                                const std::vector<glm::vec2>& imagePts,
                                                double focalPx, double cx, double cy,
                                                double* rmsPixels = nullptr) {
    const int N = static_cast<int>(modelPts.size());
    if (N < 6 || imagePts.size() != modelPts.size())
        throw std::runtime_error("fitCameraFixedIntrinsics: need at least 6 matching correspondences");
    const double f = focalPx;

    // Centre the model points (better conditioning); the offset is undone at the end.
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto& p : modelPts) mean += Eigen::Vector3d(p.x, p.y, p.z);
    mean /= N;
    std::vector<Eigen::Vector3d> X(N);
    std::vector<Eigen::Vector2d> uv(N);
    for (int i = 0; i < N; ++i) {
        X[i] = Eigen::Vector3d(modelPts[i].x, modelPts[i].y, modelPts[i].z) - mean;
        uv[i] = Eigen::Vector2d(imagePts[i].x, imagePts[i].y);
    }

    // ---- 1) linear initialisation: x_n ~ [R|t] X with x_n = K^-1 (u, v, 1) ----
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(2 * N, 12);
    for (int i = 0; i < N; ++i) {
        const double x = (uv[i].x() - cx) / f;
        const double y = (uv[i].y() - cy) / f;
        const Eigen::Vector4d Xh(X[i].x(), X[i].y(), X[i].z(), 1.0);
        A.block<1, 4>(2 * i, 0)     = Xh.transpose();
        A.block<1, 4>(2 * i, 8)     = -x * Xh.transpose();
        A.block<1, 4>(2 * i + 1, 4) = Xh.transpose();
        A.block<1, 4>(2 * i + 1, 8) = -y * Xh.transpose();
    }
    Eigen::JacobiSVD<Eigen::MatrixXd> svdA(A, Eigen::ComputeFullV);
    const Eigen::Matrix<double, 12, 1> p = svdA.matrixV().col(11);
    Eigen::Matrix<double, 3, 4> P;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 4; ++c) P(r, c) = p(4 * r + c);
    if (P(2, 3) < 0.0) P = -P;   // the centroid (origin) must be in front of the camera

    Eigen::JacobiSVD<Eigen::Matrix3d> svdM(P.leftCols<3>(), Eigen::ComputeFullU | Eigen::ComputeFullV);
    const double k = svdM.singularValues().mean();   // scale of the DLT solution
    Eigen::Matrix3d U = svdM.matrixU();
    Eigen::Matrix3d R = U * svdM.matrixV().transpose();
    if (R.determinant() < 0.0) {                      // mirrored data: nearest proper rotation, LM does the rest
        U.col(2) *= -1.0;
        R = U * svdM.matrixV().transpose();
    }
    Eigen::Vector3d t = P.col(3) / k;

    // ---- 2) Levenberg-Marquardt on the pixel reprojection error ----
    auto residuals = [&](const Eigen::Matrix3d& Rm, const Eigen::Vector3d& tv) {
        Eigen::VectorXd r(2 * N);
        for (int i = 0; i < N; ++i) {
            const Eigen::Vector3d c = Rm * X[i] + tv;
            const double z = std::max(c.z(), 1e-9);   // points behind the camera get a large error
            r(2 * i)     = f * c.x() / z + cx - uv[i].x();
            r(2 * i + 1) = f * c.y() / z + cy - uv[i].y();
        }
        return r;
    };
    auto rotation = [](const Eigen::Vector3d& w) -> Eigen::Matrix3d {
        const double a = w.norm();
        return a < 1e-15 ? Eigen::Matrix3d::Identity() : Eigen::AngleAxisd(a, w / a).toRotationMatrix();
    };

    Eigen::VectorXd r = residuals(R, t);
    double cost = r.squaredNorm();
    double lambda = 1e-3;
    for (int iter = 0; iter < 200; ++iter) {
        Eigen::MatrixXd J(2 * N, 6);
        const double eps = 1e-6;
        for (int j = 0; j < 6; ++j) {                 // numeric Jacobian: left-multiplied rotation + translation
            Eigen::Matrix<double, 6, 1> d = Eigen::Matrix<double, 6, 1>::Zero();
            d(j) = eps;
            J.col(j) = (residuals(rotation(d.head<3>()) * R, t + d.tail<3>()) - r) / eps;
        }
        const Eigen::Matrix<double, 6, 6> H = J.transpose() * J;
        const Eigen::Matrix<double, 6, 1> g = J.transpose() * r;

        bool improved = false;
        Eigen::Matrix<double, 6, 1> delta = Eigen::Matrix<double, 6, 1>::Zero();
        for (int tries = 0; tries < 20; ++tries) {
            Eigen::Matrix<double, 6, 6> Hd = H;
            for (int j = 0; j < 6; ++j) Hd(j, j) += lambda * (H(j, j) + 1e-12);
            delta = Hd.ldlt().solve(-g);
            const Eigen::Matrix3d R2 = rotation(delta.head<3>()) * R;
            const Eigen::Vector3d t2 = t + delta.tail<3>();
            const Eigen::VectorXd r2 = residuals(R2, t2);
            const double c2 = r2.squaredNorm();
            if (c2 < cost) {
                R = R2; t = t2; r = r2; cost = c2;
                lambda = std::max(lambda / 10.0, 1e-12);
                improved = true;
                break;
            }
            lambda *= 10.0;
        }
        if (!improved || delta.norm() < 1e-10) break;
    }

    t -= R * mean;   // back to the original (uncentred) model frame
    RecoveredCamera rc;
    rc.K << f, 0.0, cx,
            0.0, f, cy,
            0.0, 0.0, 1.0;
    rc.R = R;
    rc.C = -R.transpose() * t;
    if (rmsPixels) *rmsPixels = std::sqrt(cost / N);
    return rc;
}
