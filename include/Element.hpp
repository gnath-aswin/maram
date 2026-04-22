#pragma once
#include "Matrix.hpp"
#include <vector>

class Element {
public:
    virtual ~Element() = default;

    [[nodiscard]] virtual Matrix local_stiffness() const = 0;
    [[nodiscard]] virtual Matrix global_stiffness() const = 0;
    [[nodiscard]] virtual Matrix transformation_matrix() const = 0;
    [[nodiscard]] virtual std::vector<int> dof_indices() const = 0;

    // Add these:
    virtual double length() const = 0;
    virtual double I() const = 0;
    virtual double E() const = 0;
    virtual std::pair<int, int> node_ids() const = 0;
};