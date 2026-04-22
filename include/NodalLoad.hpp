#pragma once
#include "Node.hpp"
#include <memory>

class NodalLoad {
    public:
        NodalLoad(std::shared_ptr<Node> node,
                DofType dof_type,
                double value);

        int dof() const;      // global DOF index
        double value() const;

    private:
        std::shared_ptr<Node> node_;
        DofType dof_type_;
        double value_;
};