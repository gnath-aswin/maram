#include "LinearSystemSolver.hpp"

#include <cmath>
#include <stdexcept>

Vector LinearSystemSolver::solve_gaussian(Matrix A, Vector b){
    const int n = b.size();

    for (int k = 0; k < n; ++k) {
        int pivotRow = k;
        double maxValue = std::abs(A(k, k));

        for (int i = k + 1; i < n; ++i) {
            if (std::abs(A(i, k)) > maxValue) {
                maxValue = std::abs(A(i, k));
                pivotRow = i;
            }
        }

        if (maxValue < 1e-14) {
            throw std::runtime_error("Singular matrix detected.");
        }

        if (pivotRow != k) {
            for (int j = 0; j < n; ++j) {
                std::swap(A(k, j), A(pivotRow, j));
            }
            std::swap(b[k], b[pivotRow]);
        }

        for (int i = k + 1; i < n; ++i) {
            const double factor = A(i, k) / A(k, k);
            for (int j = k; j < n; ++j) {
                A(i, j) -= factor * A(k, j);
            }
            b[i] -= factor * b[k];
        }
    }

    Vector x(n, 0.0);
    for (int i = n - 1; i >= 0; --i) {
        double sum = 0.0;
        for (int j = i + 1; j < n; ++j) {
            sum += A(i, j) * x[j];
        }
        x[i] = (b[i] - sum) / A(i, i);
    }

    return x;
}