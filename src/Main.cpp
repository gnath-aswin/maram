#include "Mesh.hpp"
#include "EulerBernoulliBeamElement.hpp"
#include "Model.hpp"
#include "NodalLoad.hpp"
#include "PrescribedDof.hpp"
#include "PostProcessor.hpp"

#include <iostream>
#include <memory>

int main() {
    try {
        // Material
        constexpr double E = 210e9;
        auto material = std::make_shared<Material>(E);

        constexpr double radius = 0.02;

        Mesh mesh;

        //Build geometry using line mesher

        // Trunk
        auto trunk = mesh.create_line(0.0, 0.0, 1.0, 0.0, 2);
        mesh.connect_line(trunk, material, radius);

        // Branch down
        auto branch_down = mesh.create_line(1.0, 0.0, 1.25, -0.75, 1);
        mesh.connect_line(branch_down, material, radius);

        // Branch up
        auto branch_up = mesh.create_line(1.0, 0.0, 1.25, 0.75, 1);
        mesh.connect_line(branch_up, material, radius);

        // Model
        Model model(mesh);

        // Boundary conditions (fix left end of trunk)
        auto n0 = trunk.front();

        model.add_boundary_condition(PrescribedDof(n0, DofType::UX, 0.0));
        model.add_boundary_condition(PrescribedDof(n0, DofType::UY, 0.0));
        model.add_boundary_condition(PrescribedDof(n0, DofType::RZ, 0.0));

        // Loads
        auto n2 = trunk.back();         // right end
        auto n4 = branch_up.back();     // top branch end

        model.add_load(NodalLoad(n2, DofType::UY, -2000.0));
        model.add_load(NodalLoad(n4, DofType::UY, -500.0));

        // Solve
        model.solve();

        // Post-processing
        PostProcessor processor(model);
        processor.print_nodal_results();
        processor.compute_element_moments();
        processor.compute_stress(radius);
        processor.compute_element_forces();
        processor.export_vtk("tree.vtk");

        std::cout << "\nSimulation completed successfully.\n";
    }
    catch (const std::exception& ex) {
        std::cerr << "Error: " << ex.what() << '\n';
        return 1;
    }

    return 0;
}