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
        constexpr double tipLoad = -1000.0;
        constexpr int numberOfElements = 4;

        // Mesh
        Mesh mesh;
        std::vector<std::shared_ptr<Node>> nodes;

        // Create nodes (2D now!)
        for (int i = 0; i <= numberOfElements; ++i) {
            double x = totalLength * static_cast<double>(i) / numberOfElements;
            double y = 0.0;

            auto node = mesh.create_node(x, y);

            // 🔥 Activate DOFs
            node->activate_dof(DofType::UX);
            node->activate_dof(DofType::UY);
            node->activate_dof(DofType::RZ);

            nodes.push_back(node);
        }

        // Elements
        for (int e = 0; e < numberOfElements; ++e) {
            mesh.add_element(
                std::make_shared<EulerBernoulliBeamElement>(
                    nodes[e], nodes[e + 1], material, radius
                )
            );
        }

        // Model
        Model model(mesh);

        // Boundary conditions (fixed left end)
        model.add_boundary_condition(
            PrescribedDof(nodes[0], DofType::UX, 0.0)
        );
        model.add_boundary_condition(
            PrescribedDof(nodes[0], DofType::UY, 0.0)
        );
        model.add_boundary_condition(
            PrescribedDof(nodes[0], DofType::RZ, 0.0)
        );

        // ↓ Load (vertical downward)
        model.add_load(
            NodalLoad(nodes.back(), DofType::UY, tipLoad)
        );

        // Solve
        model.solve();

        // Post-processing
        PostProcessor processor(model);
        processor.print_nodal_results();
        processor.compute_element_moments();
        processor.compute_stress(radius);
        processor.export_vtk("beam.vtk", 1000.0);

        // Analytical solution (cantilever beam)
        double I = M_PI * std::pow(radius, 4) / 4.0;

        const double exactTip =
            tipLoad * std::pow(totalLength, 3) / (3.0 * E * I);

        const double femTip =
            model.displacements()[nodes.back()->dof(DofType::UY)];

        std::cout << "\nTip deflection comparison\n";
        std::cout << "------------------------------------------------\n";
        std::cout << "FEM tip deflection   = " << femTip << " m\n";
        std::cout << "Exact tip deflection = " << exactTip << " m\n";
        std::cout << "Absolute error       = "
                  << std::abs(femTip - exactTip) << " m\n";
    }
    catch (const std::exception& ex) {
        std::cerr << "Error: " << ex.what() << '\n';
        return 1;
    }

    return 0;
}