#pragma once

#include <eigen3/Eigen/Core>
#include <vector>

/**
 * @brief Aligned vector of Eigen fixed-size vectors.
 *
 * This template alias ensures proper memory alignment when storing
 * Eigen fixed-size vectors in STL containers.
 *
 * @tparam dim Dimension of the Eigen vector (2, 3, or 4)
 */
template <int dim>
using TypeVectorVecd =
    typename std::vector<Eigen::Matrix<double, dim, 1>,
                         Eigen::aligned_allocator<Eigen::Matrix<double, dim, 1>>>;

/** @brief 4D vector container type */
typedef TypeVectorVecd<4> VectorVec4d;

/** @brief 3D vector container type */
typedef TypeVectorVecd<3> VectorVec3d;

/** @brief 2D vector container type */
typedef TypeVectorVecd<2> VectorVec2d;

/** @brief 2D double-precision Eigen vector */
typedef Eigen::Vector2d Vec2d;

/** @brief 3D double-precision Eigen vector */
typedef Eigen::Vector3d Vec3d;

/** @brief 4D double-precision Eigen vector */
typedef Eigen::Vector4d Vec4d;

/** @brief 2D integer Eigen vector */
typedef Eigen::Vector2i Vec2i;

/** @brief 3D integer Eigen vector */
typedef Eigen::Vector3i Vec3i;

/** @brief 2x2 double-precision Eigen matrix */
typedef Eigen::Matrix2d Mat2d;

/** @brief 3x3 double-precision Eigen matrix */
typedef Eigen::Matrix3d Mat3d;

/** @brief Dynamic-size double-precision Eigen matrix */
typedef Eigen::MatrixXd MatXd;

/** @brief Dynamic-size double-precision Eigen vector */
typedef Eigen::VectorXd VecXd;
