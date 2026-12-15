#pragma once
// Splits the 3x4 camera matrix from CameraRecoveryEngine::RecoverCamera into K [R | -R C]:
// intrinsics K (pixels), rotation R and camera centre C, all w.r.t. the model's local space.
// The DLT returns P only up to scale and sign, so a model point known to be in front of the
// camera (any joint used in the fit) is used to fix the sign.

#include <Eigen/Dense>
#include <glm/glm.hpp>

struct RecoveredCamera {
    Eigen::Matrix3d K;   // intrinsics in pixels, K(2,2) = 1: fx = K(0,0), fy = K(1,1), cx = K(0,2), cy = K(1,2)
    Eigen::Matrix3d R;   // rows = camera x (right), y (down), z (forward) axes expressed in model space
    Eigen::Vector3d C;   // camera centre in model space
};

inline RecoveredCamera decomposeCameraMatrix(Eigen::Matrix<double, 3, 4> P, const glm::vec3& refInFront) {
    if ((P * Eigen::Vector4d(refInFront.x, refInFront.y, refInFront.z, 1.0)).z() < 0.0) P = -P;

    const Eigen::Matrix3d M = P.leftCols<3>();
    RecoveredCamera rc;
    rc.C = -M.inverse() * P.col(3);

    // RQ decomposition M = K R, done as a QR decomposition of (J M)^T with J the exchange matrix
    Eigen::Matrix3d J = Eigen::Matrix3d::Zero();
    J(0, 2) = J(1, 1) = J(2, 0) = 1.0;
    Eigen::HouseholderQR<Eigen::Matrix3d> qr((J * M).transpose());
    const Eigen::Matrix3d Q = qr.householderQ();
    const Eigen::Matrix3d Rr = qr.matrixQR().triangularView<Eigen::Upper>();
    Eigen::Matrix3d K = J * Rr.transpose() * J;
    Eigen::Matrix3d R = J * Q.transpose();

    for (int i = 0; i < 3; ++i) {          // focal lengths must be positive
        if (K(i, i) < 0.0) { K.col(i) *= -1.0; R.row(i) *= -1.0; }
    }
    rc.K = K / K(2, 2);
    rc.R = R;
    return rc;   // if R.determinant() < 0 the 2D and 3D points are mirrored w.r.t. each other
}
