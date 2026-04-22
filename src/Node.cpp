
#include "Node.hpp"
#include <stdexcept>

// Node holds node numbering and the geometry
Node::Node(int id, double x, double y):id_(id), x_(x), y_(y){}

int Node::id() const{ return id_;}
double Node::x() const { return x_;}
double Node::y() const { return y_;}

void Node::activate_dof(DofType type){
    dof_indices_[type] = -1;
}

bool Node::has_dof(DofType type) const{
    return dof_indices_.count(type);
}

void Node::set_dof_index(DofType type, int index){
    if(!(has_dof(type))){
        std::runtime_error("Dof not activated");
    }
    else{
        dof_indices_[type] = index;
    }
}

int Node::dof(DofType type) const {
    auto it = dof_indices_.find(type);
    if (it == dof_indices_.end()) {
        throw std::runtime_error("DOF not found");
    }
    return it->second;
}

