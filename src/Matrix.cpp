#include "Matrix.hpp"
#include <stdexcept>

Matrix::Matrix(int rows, int cols, double value)
    : rows_(rows), cols_(cols),
      data_(rows, std::vector<double>(cols, value)) {}

int Matrix::rows() const { return rows_; }
int Matrix::cols() const { return cols_; }

double& Matrix::operator()(int row, int col) {
    return data_.at(row).at(col);
}

const double& Matrix::operator()(int row, int col) const {
    return data_.at(row).at(col);
}


void Matrix::set_zero() {
    for (auto& row : data_) {
        for (auto& val : row) {
            val = 0.0;
        }
    }
}

Matrix Matrix::transpose() const {
    Matrix result(cols_, rows_, 0.0);

    for (int i = 0; i < rows_; ++i) {
        for (int j = 0; j < cols_; ++j) {
            result(j, i) = (*this)(i, j);
        }
    }

    return result;
}

Matrix Matrix::operator*(const Matrix& B) const {
    const Matrix& A = *this;

    if (A.cols() != B.rows()) {
        throw std::runtime_error("Matrix multiplication dimension mismatch");
    }

    Matrix result(A.rows(), B.cols(), 0.0);

    for (int i = 0; i < A.rows(); ++i) {
        for (int j = 0; j < B.cols(); ++j) {
            for (int k = 0; k < A.cols(); ++k) {
                result(i, j) += A(i, k) * B(k, j);
            }
        }
    }

    return result;
}

Vector Matrix::operator*(const Vector& v) const {
    if (cols() != v.size()) {
        throw std::runtime_error("Matrix-Vector size mismatch");
    }

    Vector result(rows(), 0.0);

    for (int i = 0; i < rows(); ++i) {
        for (int j = 0; j < cols(); ++j) {
            result[i] += (*this)(i,j) * v[j];
        }
    }

    return result;
}