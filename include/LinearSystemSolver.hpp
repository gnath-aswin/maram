#pragma once

#include "Vector.hpp"
#include "Matrix.hpp"

class LinearSystemSolver{
    public:
        static Vector solve_gaussian(Matrix A, Vector b);
};