#include "Mesh.hpp"
#include "Node.hpp" 
#include "EulerBernoulliBeamElement.hpp"

#include <cmath>

// Create individual node
std::shared_ptr<Node> Mesh::create_node(double x, double y) {
    auto k = key(x, y);

    // Check if node already exists, returns the existing node
    auto it = node_registry_.find(k);
    if (it != node_registry_.end()) {
        return it->second;
    }

    // Create new node
    int id = nodes_.size();
    auto node = std::make_shared<Node>(id, x, y);

    // Auto activate DOFs
    node->activate_dof(DofType::UX);
    node->activate_dof(DofType::UY);
    node->activate_dof(DofType::RZ);

    nodes_.push_back(node);
    node_registry_[k] = node;

    return node;
}   

// Add element
void Mesh::add_element(std::shared_ptr<Element> element) {
    elements_.push_back(std::move(element));
}

// Line Mesher
std::vector<std::shared_ptr<Node>> Mesh::create_line(double x1, double y1,
                                                     double x2, double y2,
                                                     int n_elements){

    std::vector<std::shared_ptr<Node>> line_nodes;

    for(int i=0; i<=n_elements; ++i){
        double t = static_cast<double>(i)/n_elements;

        double x = x1 + t * (x2 - x1);
        double y = y1 + t * (y2 - y1);

        line_nodes.push_back(create_node(x, y));
    }

    return line_nodes;
}

// *** Using Bernoulli Element for now ***
void Mesh::connect_line(const std::vector<std::shared_ptr<Node>>& nodes,
                        std::shared_ptr<Material> material,
                        double radius){

    for (int i = 0; i < nodes.size() - 1; ++i) {
        add_element(std::make_shared<EulerBernoulliBeamElement>(
            nodes[i], nodes[i+1], material, radius
        ));
    }
}

// Return all the nodes reference
const std::vector<std::shared_ptr<Node>>& Mesh::nodes() const {
    return nodes_;
}

// Return all the element reference
const std::vector<std::shared_ptr<Element>>& Mesh::elements() const {
    return elements_;
}

// Assigning index for all the dofs
void Mesh::assign_dofs(){
    int counter = 0;
    for(auto& node : nodes_){
        for (auto dof_type : {DofType::UX, DofType::UY, DofType::RZ})
            if(node->has_dof(dof_type)){
                node->set_dof_index(dof_type, counter++);
            }
    }
    total_dofs_ = counter;
}

int Mesh::number_dofs() const {
    return total_dofs_;
}

// Quantize Keys for node registry 
std::pair<double,double> Mesh::key(double x, double y) const {
    double xr = std::round(x / tol_) * tol_;
    double yr = std::round(y / tol_) * tol_;
    return {xr, yr};
}