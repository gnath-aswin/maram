#pragma once
#include "Matrix.hpp"
#include "Mesh.hpp"
#include "Vector.hpp"
#include "NodalLoad.hpp"
#include "PrescribedDof.hpp"

class Model{
    public:
        Model(Mesh& mesh);

        void add_load(const NodalLoad& load);

        void add_boundary_condition(const PrescribedDof& bc);

        void solve();

        [[nodiscard]] const Mesh& mesh() const;

        [[nodiscard]] const Vector& displacements() const;

        [[nodiscard]] const Vector& reactions() const;

    
    private:
        Mesh mesh_;
        Matrix K_;
        Vector U_;
        Vector F_;
        Vector R_;
        std::vector<NodalLoad> loads_;
        std::vector<PrescribedDof> boundary_conditions_;

        void initialize_();

        void apply_boundary_conditions_(Matrix& K, Vector& F) const;

        void assemble_stiffness_();

        void assemble_force_();

        void compute_reactions_();

};