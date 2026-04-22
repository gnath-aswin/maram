#pragma once
#include "Vector.hpp"
#include <vector>

class Matrix {
public:
    Matrix(int rows = 0, int cols = 0, double value = 0.0);

    int rows() const;
    int cols() const;

    double& operator()(int row, int col);
    const double& operator()(int row, int col) const;

    void set_zero();    
    Matrix transpose() const;
    Matrix operator*(const Matrix& other) const;
    Vector operator*(const Vector& v) const;
private:
    int rows_{};
    int cols_{};
    std::vector<std::vector<double>> data_;
};