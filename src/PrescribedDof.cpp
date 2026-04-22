#include "PrescribedDof.hpp"

PrescribedDof::PrescribedDof(std::shared_ptr<Node> node,
                             DofType dof_type,
                             double value)
    : node_(std::move(node)), dof_type_(dof_type), value_(value) {}

int PrescribedDof::dof() const {
    return node_->dof(dof_type_);
}

double PrescribedDof::value() const {
    return value_;
}