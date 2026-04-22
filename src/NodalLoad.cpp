#include "NodalLoad.hpp"
#include <memory>


NodalLoad::NodalLoad(std::shared_ptr<Node> node,
              DofType dof_type,
              double value)
              :node_(std::move(node)), 
              dof_type_(dof_type),
              value_(value){}

// global DOF index
int NodalLoad::dof() const {
    return node_->dof(dof_type_);
}   

double NodalLoad::value() const{
    return value_;
}
