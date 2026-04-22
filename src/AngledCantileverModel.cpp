#include "Mesh.hpp"
#include "Node.hpp"
#include "EulerBernoulliBeamElement.hpp"
#include "Model.hpp"
#include "NodalLoad.hpp"
#include "PrescribedDof.hpp"
#include "PostProcessor.hpp"

#include <iostream>
#include <vector>
#include <memory>
#include <cmath>

int main() {
    try {
        // Material and geometry
        constexpr double E = 210e9;
        auto material = std::make_shared<Material>(E);

        constexpr double radius = 0.02;
        constexpr double totalLength = 1.0;
        constexpr double tipLoad = 5000.0;
        constexpr int numberOfElements = 4;

        Mesh mesh;
        auto n0 = mesh.create_node(0.0, 0.0);
        auto n1 = mesh.create_node(0.5, 0.0);
        auto n2 = mesh.create_node(1.0, 0.2);
        auto n3 = mesh.create_node(1.5, 0.4);

        for (auto& n : {n0, n1, n2, n3}) {
            n->activate_dof(DofType::UX);
            n->activate_dof(DofType::UY);
            n->activate_dof(DofType::RZ);
        }

        mesh.add_element(std::make_shared<EulerBernoulliBeamElement>(n0, n1, material, radius));
        mesh.add_element(std::make_shared<EulerBernoulliBeamElement>(n1, n2, material, radius));
        mesh.add_element(std::make_shared<EulerBernoulliBeamElement>(n2, n3, material, radius));

        Model model(mesh);

        // Boundary conditions (fixed left end)
        model.add_boundary_condition(
            PrescribedDof(n0, DofType::UX, 0.0)
        );
        model.add_boundary_condition(
            PrescribedDof(n0, DofType::UY, 0.0)
        );
        model.add_boundary_condition(
            PrescribedDof(n0, DofType::RZ, 0.0)
        );

        // ↓ Load (vertical downward)
        model.add_load(
            NodalLoad(n3, DofType::UX, tipLoad)
        );
        
        model.solve();
        // Post-processing
        PostProcessor processor(model);
        processor.print_nodal_results();
        processor.compute_element_moments();
        processor.compute_stress(radius);
        processor.export_vtk("beam.vtk");

    }
    catch (const std::exception& ex) {
        std::cerr << "Error: " << ex.what() << '\n';
        return 1;
    }

    return 0;
}