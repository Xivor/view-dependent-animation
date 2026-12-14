#pragma once

// Include Eigen
#define EIGEN_NO_DEBUG
#define EIGEN_INITIALIZE_MATRICES_BY_ZERO
#include "glm/glm.hpp"
#include "Eigen/Sparse"
#include <cstdint>
#include <vector>

// Uniform-Laplacian surface deformation, solved with a sparse Cholesky factorisation.
//
// IMPORTANT: it must run on a WELDED mesh (one vertex per distinct position). The render mesh duplicates the
// vertices on every UV seam; solving on it tears the surface open along the seams, because the copies are not
// connected to each other and only one of them is moved by a handle (see RiggedMesh::m_weldId).
//
// Minimises   || L p - delta ||^2 + w^2 * sum_h || p_h - t_h ||^2     (delta = L * rest positions)
// via its normal equations (L^T L + w^2 C^T C) p = L^T delta + w^2 C^T t. The matrix only depends on WHICH vertices
// are handles, so it is factorised once (laplacian_build) and each new set of targets is a cheap solve.
struct LaplacianSystem {
    Eigen::SparseMatrix<double> L;                                    // uniform Laplacian, N x N
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;        // factorisation of the normal matrix
    Eigen::MatrixX3d restPos;                                         // N x 3
    Eigen::MatrixX3d delta;                                           // differential coordinates of the rest shape
    std::vector<int> handles;                                         // welded vertex ids, in the order of the targets
    double handleWeight = 1.0;
    bool valid = false;
};

// oneRing[i] = neighbours of welded vertex i. handles must be unique.
void laplacian_build(LaplacianSystem& sys,
                     const std::vector<std::vector<uint32_t>>& oneRing,
                     const std::vector<glm::vec3>& restPos,
                     const std::vector<int>& handles,
                     double handleWeight = 1.0);

// targets[k] = new position of sys.handles[k]; out receives the new position of every welded vertex.
void laplacian_solve(const LaplacianSystem& sys,
                     const std::vector<glm::vec3>& targets,
                     std::vector<glm::vec3>& out);
