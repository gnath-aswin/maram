#include "Model.hpp"
#include "LinearSystemSolver.hpp"

#include <iostream>

Model::Model(Mesh& mesh): mesh_(mesh){}

void Model::add_load(const NodalLoad& load){
    loads_.push_back(load);
}

void Model::add_boundary_condition(const PrescribedDof& bc){
    boundary_conditions_.push_back(bc);
}

void Model::solve(){
    Model::initialize_();
    Model::assemble_stiffness_();
    Model::assemble_force_();

    Matrix K_modified = K_;
    Vector F_modified = F_;

    Model::apply_boundary_conditions_(K_modified, F_modified);
    U_ = LinearSystemSolver::solve_gaussian(K_modified, F_modified);
    Model::compute_reactions_();

}       

void Model::initialize_() {
    mesh_.assign_dofs();
    const int ndofs = mesh_.number_dofs();

    K_ = Matrix(ndofs, ndofs, 0.0);
    F_ = Vector(ndofs, 0.0);
    U_ = Vector(ndofs, 0.0);
    R_ = Vector(ndofs, 0.0);
}

void Model::assemble_stiffness_(){
    K_.set_zero();
    
    for(const auto& element: mesh_.elements()){
        const Matrix Ke = element->global_stiffness();
        const auto dofs = element->dof_indices();
        const int nd = dofs.size();
        for (int a = 0; a < nd; ++a) {
            for (int b = 0; b < nd; ++b) {
                if (dofs[a] < 0 || dofs[b] < 0) {
                    throw std::runtime_error("Invalid DOF index");
                }
                K_(dofs[a], dofs[b]) += Ke(a, b);
            }
        }
    }
}

void Model::assemble_force_(){
    F_.set_zero();
    for(const auto& load:loads_){
        F_[load.dof()] += load.value();
    }
}

void Model::apply_boundary_conditions_(Matrix& K_modified, Vector& F_modified) const{
    const int n = K_modified.rows();

    for (const auto& bc : boundary_conditions_) {
        const int dof = bc.dof();
        const double value = bc.value();
        
        // RHS Update
        for (int i = 0; i < n; ++i) {
            F_modified[i] -= K_modified(i, dof) * value;
        }
        // Zeroing rows
        for (int j = 0; j < n; ++j) {
            K_modified(dof, j) = 0.0;
        }
        // Zeroing column
        for (int i = 0; i < n; ++i) {
            K_modified(i, dof) = 0.0;
        }
        // Set diagonal
        K_modified(dof, dof) = 1.0;

        F_modified[dof] = value;
    }
}


void Model::compute_reactions_() {
    const int n = mesh_.number_dofs();
    R_.set_zero();

    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            R_[i] += K_(i, j) * U_[j];
        }
        R_[i] -= F_[i];
    }
}
const Mesh& Model::mesh() const { return mesh_; }

const Vector& Model::displacements() const { return U_; }

const Vector& Model::reactions() const { return R_;}