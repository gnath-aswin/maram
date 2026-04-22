#pragma once

#include "Node.hpp"
#include "Element.hpp"
#include "Material.hpp"
#include "EulerBernoulliBeamElement.hpp"

#include <vector>
#include <memory>
#include <map>

class Mesh{
    public:
        std::shared_ptr<Node> create_node(double x, double y);
        void add_element(std::shared_ptr<Element> element); 

        // Line meshing functions
        std::vector<std::shared_ptr<Node>> create_line(double x1, double y1, double x2, double y2, int n_elements);
        void connect_line(const std::vector<std::shared_ptr<Node>>& nodes, std::shared_ptr<Material> material, double radius);

        [[nodiscard]] const std::vector<std::shared_ptr<Node>>& nodes() const;
        [[nodiscard]] const std::vector<std::shared_ptr<Element>>& elements() const;

        [[nodiscard]] int number_dofs() const;
        void assign_dofs();
        
    private:
        std::vector<std::shared_ptr<Node>> nodes_;
        std::vector<std::shared_ptr<Element>> elements_; 
        int total_dofs_{0};   
        // Node registry for reuse of nodes
        std::map<std::pair<double, double>, std::shared_ptr<Node>> node_registry_; 
        std::pair<double,double> key(double x, double y) const;
        double tol_ = 1e-6;       
};
