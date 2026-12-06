#include "Deformation.h"

namespace {
// Tiny pull towards the rest pose: keeps the system non-singular (isolated vertices, no handles) without
// visibly affecting the result.
constexpr double kRegularization = 1e-8;
}

void laplacian_build(LaplacianSystem& sys,
                     const std::vector<std::vector<uint32_t>>& oneRing,
                     const std::vector<glm::vec3>& restPos,
                     const std::vector<int>& handles,
                     double handleWeight) {
    sys.valid = false;
    sys.handles = handles;
    sys.handleWeight = handleWeight;
    const int N = static_cast<int>(restPos.size());
    if (N == 0 || handles.empty() || oneRing.size() != restPos.size()) return;

    // Uniform Laplacian L = I - D^-1 A, built from triplets (O(N * degree)).
    std::vector<Eigen::Triplet<double>> trip;
    trip.reserve(static_cast<size_t>(N) * 7);
    for (int i = 0; i < N; ++i) {
        const auto& ring = oneRing[i];
        if (ring.empty()) continue;
        const double w = 1.0 / static_cast<double>(ring.size());
        trip.emplace_back(i, i, 1.0);
        for (uint32_t j : ring) trip.emplace_back(i, static_cast<int>(j), -w);
    }
    sys.L.resize(N, N);
    sys.L.setFromTriplets(trip.begin(), trip.end());

    sys.restPos.resize(N, 3);
    for (int i = 0; i < N; ++i) sys.restPos.row(i) << restPos[i].x, restPos[i].y, restPos[i].z;
    sys.delta = sys.L * sys.restPos;

    // Normal matrix  L^T L + w^2 C^T C + eps I
    std::vector<double> diag(N, kRegularization);
    for (int h : handles) diag[h] += handleWeight * handleWeight;
    std::vector<Eigen::Triplet<double>> dtrip;
    dtrip.reserve(N);
    for (int i = 0; i < N; ++i) dtrip.emplace_back(i, i, diag[i]);
    Eigen::SparseMatrix<double> D(N, N);
    D.setFromTriplets(dtrip.begin(), dtrip.end());

    Eigen::SparseMatrix<double> A = sys.L.transpose() * sys.L + D;
    A.makeCompressed();
    sys.solver.compute(A);
    sys.valid = (sys.solver.info() == Eigen::Success);
}

void laplacian_solve(const LaplacianSystem& sys,
                     const std::vector<glm::vec3>& targets,
                     std::vector<glm::vec3>& out) {
    const int N = static_cast<int>(sys.L.rows());
    Eigen::MatrixX3d rhs = sys.L.transpose() * sys.delta;
    rhs += kRegularization * sys.restPos;
    const double w2 = sys.handleWeight * sys.handleWeight;
    for (size_t k = 0; k < sys.handles.size() && k < targets.size(); ++k) {
        rhs.row(sys.handles[k]) += w2 * Eigen::RowVector3d(targets[k].x, targets[k].y, targets[k].z);
    }
    const Eigen::MatrixX3d X = sys.solver.solve(rhs);
    out.resize(N);
    for (int i = 0; i < N; ++i) {
        out[i] = glm::vec3(static_cast<float>(X(i, 0)), static_cast<float>(X(i, 1)), static_cast<float>(X(i, 2)));
    }
}
