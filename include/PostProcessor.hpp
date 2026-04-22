#pragma once

#include "Model.hpp"

class PostProcessor {
public:
    explicit PostProcessor(const Model& model) : model_(model) {}

    void print_nodal_results() const;
    void compute_element_moments() const;
    void compute_stress(double y) const;
    void compute_element_forces() const;
    void export_vtk(const std::string& filename) const;

private:
    const Model& model_;
};