#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>
#include <vector>

namespace truck_model {

// Row-major matrix sized at run time. The identification layer only needs it
// for normal equations with a handful of parameters and for the batch checks in
// the tests, so it stays a thin wrapper around std::vector.
class DenseMatrix {
public:
    DenseMatrix() = default;
    DenseMatrix(std::size_t rows, std::size_t cols, double value = 0.0)
        : rows_(rows), cols_(cols), data_(rows * cols, value) {}

    [[nodiscard]] static DenseMatrix identity(std::size_t size) {
        DenseMatrix result(size, size);
        for (std::size_t i = 0; i < size; ++i) {
            result(i, i) = 1.0;
        }
        return result;
    }

    [[nodiscard]] std::size_t rows() const noexcept { return rows_; }
    [[nodiscard]] std::size_t cols() const noexcept { return cols_; }

    double& operator()(std::size_t row, std::size_t col) {
        return data_[row * cols_ + col];
    }
    double operator()(std::size_t row, std::size_t col) const {
        return data_[row * cols_ + col];
    }

private:
    std::size_t rows_{};
    std::size_t cols_{};
    std::vector<double> data_;
};

// Lower Cholesky factor of a symmetric positive definite matrix. Returns false
// when a pivot is not strictly positive, leaving `lower` unspecified.
[[nodiscard]] inline bool choleskyFactor(
    const DenseMatrix& matrix,
    DenseMatrix& lower) {
    const std::size_t n = matrix.rows();
    if (matrix.cols() != n) {
        throw std::invalid_argument("choleskyFactor needs a square matrix");
    }
    lower = DenseMatrix(n, n);
    for (std::size_t j = 0; j < n; ++j) {
        double pivot = matrix(j, j);
        for (std::size_t k = 0; k < j; ++k) {
            pivot -= lower(j, k) * lower(j, k);
        }
        if (!(pivot > 0.0) || !std::isfinite(pivot)) {
            return false;
        }
        lower(j, j) = std::sqrt(pivot);
        for (std::size_t i = j + 1; i < n; ++i) {
            double value = matrix(i, j);
            for (std::size_t k = 0; k < j; ++k) {
                value -= lower(i, k) * lower(j, k);
            }
            lower(i, j) = value / lower(j, j);
        }
    }
    return true;
}

// Solves L L^T x = b for a factor produced by choleskyFactor.
[[nodiscard]] inline std::vector<double> choleskySolve(
    const DenseMatrix& lower,
    const std::vector<double>& rhs) {
    const std::size_t n = lower.rows();
    if (rhs.size() != n) {
        throw std::invalid_argument("choleskySolve size mismatch");
    }
    std::vector<double> y(n);
    for (std::size_t i = 0; i < n; ++i) {
        double value = rhs[i];
        for (std::size_t k = 0; k < i; ++k) {
            value -= lower(i, k) * y[k];
        }
        y[i] = value / lower(i, i);
    }
    std::vector<double> x(n);
    for (std::size_t ii = n; ii-- > 0;) {
        double value = y[ii];
        for (std::size_t k = ii + 1; k < n; ++k) {
            value -= lower(k, ii) * x[k];
        }
        x[ii] = value / lower(ii, ii);
    }
    return x;
}

[[nodiscard]] inline DenseMatrix choleskyInverse(const DenseMatrix& lower) {
    const std::size_t n = lower.rows();
    DenseMatrix inverse(n, n);
    std::vector<double> unit(n, 0.0);
    for (std::size_t column = 0; column < n; ++column) {
        std::fill(unit.begin(), unit.end(), 0.0);
        unit[column] = 1.0;
        const auto solved = choleskySolve(lower, unit);
        for (std::size_t row = 0; row < n; ++row) {
            inverse(row, column) = solved[row];
        }
    }
    return inverse;
}

// Eigen-decomposition of a symmetric matrix by cyclic Jacobi rotations.
// Eigenvalues come back in ascending order; column k of `vectors` belongs to
// values[k]. Intended for the 3x3 and 4x4 information matrices of the
// identification layer, where Jacobi is exact to rounding and branch-free.
inline void symmetricEigen(
    DenseMatrix matrix,
    std::vector<double>& values,
    DenseMatrix& vectors) {
    const std::size_t n = matrix.rows();
    if (matrix.cols() != n) {
        throw std::invalid_argument("symmetricEigen needs a square matrix");
    }
    vectors = DenseMatrix::identity(n);
    for (int sweep = 0; sweep < 100; ++sweep) {
        double offDiagonal = 0.0;
        for (std::size_t p = 0; p < n; ++p) {
            for (std::size_t q = p + 1; q < n; ++q) {
                offDiagonal += matrix(p, q) * matrix(p, q);
            }
        }
        if (offDiagonal < 1.0e-30) {
            break;
        }
        for (std::size_t p = 0; p < n; ++p) {
            for (std::size_t q = p + 1; q < n; ++q) {
                if (std::abs(matrix(p, q)) < 1.0e-300) {
                    continue;
                }
                const double theta =
                    (matrix(q, q) - matrix(p, p)) / (2.0 * matrix(p, q));
                const double t =
                    (theta >= 0.0 ? 1.0 : -1.0) /
                    (std::abs(theta) + std::sqrt(theta * theta + 1.0));
                const double c = 1.0 / std::sqrt(t * t + 1.0);
                const double s = t * c;
                for (std::size_t k = 0; k < n; ++k) {
                    const double mkp = matrix(k, p);
                    const double mkq = matrix(k, q);
                    matrix(k, p) = c * mkp - s * mkq;
                    matrix(k, q) = s * mkp + c * mkq;
                }
                for (std::size_t k = 0; k < n; ++k) {
                    const double mpk = matrix(p, k);
                    const double mqk = matrix(q, k);
                    matrix(p, k) = c * mpk - s * mqk;
                    matrix(q, k) = s * mpk + c * mqk;
                }
                for (std::size_t k = 0; k < n; ++k) {
                    const double vkp = vectors(k, p);
                    const double vkq = vectors(k, q);
                    vectors(k, p) = c * vkp - s * vkq;
                    vectors(k, q) = s * vkp + c * vkq;
                }
            }
        }
    }
    std::vector<std::size_t> order(n);
    for (std::size_t i = 0; i < n; ++i) {
        order[i] = i;
    }
    std::sort(order.begin(), order.end(), [&matrix](std::size_t a, std::size_t b) {
        return matrix(a, a) < matrix(b, b);
    });
    values.assign(n, 0.0);
    DenseMatrix sorted(n, n);
    for (std::size_t k = 0; k < n; ++k) {
        values[k] = matrix(order[k], order[k]);
        for (std::size_t row = 0; row < n; ++row) {
            sorted(row, k) = vectors(row, order[k]);
        }
    }
    vectors = std::move(sorted);
}

}  // namespace truck_model
