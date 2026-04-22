#include "PostProcessor.hpp"
#include <iostream>
#include <iomanip>
#include <fstream>
#include <cmath>

void PostProcessor::print_nodal_results() const {
    std::cout << std::fixed << std::setprecision(6);

    const auto& U = model_.displacements();
    const auto& R = model_.reactions();

    std::cout << "\nNodal results\n";
    std::cout << "------------------------------------------------\n";
    std::cout << "Node\t x\t y\t ux\t uy\t rz\n";
    std::cout << "------------------------------------------------\n";

    for (const auto& node : model_.mesh().nodes()) {
        int ux = node->dof(DofType::UX);
        int uy = node->dof(DofType::UY);
        int rz = node->dof(DofType::RZ);

        std::cout << node->id()
                  << "\t " << node->x()
                  << "\t " << node->y()
                  << "\t " << U[ux]
                  << "\t " << U[uy]
                  << "\t " << U[rz] << "\n";
    }

    std::cout << "\nReaction vector\n";
    std::cout << "------------------------------------------------\n";
    for (int i = 0; i < R.size(); ++i) {
        std::cout << "DOF " << i << ": " << R[i] << '\n';
    }
}

void PostProcessor::compute_element_moments() const {
    std::cout << "\nElement bending moments (midpoint)\n";
    std::cout << "-----------------------------------\n";

    const auto& U = model_.displacements();

    int e_id = 0;

    for (const auto& element : model_.mesh().elements()) {
        auto dofs = element->dof_indices();

        double theta1 = U[dofs[2]];
        double theta2 = U[dofs[5]];

        double L = element->length();

        double curvature = (theta2 - theta1) / L;

        double M = element->E() * element->I() * curvature;

        std::cout << "Element " << e_id++
                  << " | M = " << M << " Nm\n";
    }
}

void PostProcessor::compute_stress(double y) const {
    std::cout << "\nElement stress at y = " << y << "\n";
    std::cout << "-----------------------------------\n";

    const auto& U = model_.displacements();

    int e_id = 0;

    for (const auto& element : model_.mesh().elements()) {
        auto dofs = element->dof_indices();

        // rotations
        double theta1 = U[dofs[2]];
        double theta2 = U[dofs[5]];

        double L = element->length();

        // curvature
        double curvature = (theta2 - theta1) / L;

        // strain
        double strain = -y * curvature;

        // stress
        double E = element->E();
        double stress = E * strain;

        std::cout << "Element " << e_id++
                  << " | stress = " << stress << " Pa\n";
    }
}

void PostProcessor::compute_element_forces() const {
    std::cout << "\nElement internal forces (local)\n";
    std::cout << "-----------------------------------\n";

    const auto& U = model_.displacements();

    int e_id = 0;

    for (const auto& element : model_.mesh().elements()) {
        auto dofs = element->dof_indices();

        Vector u(6);
        for (int i = 0; i < 6; ++i) {
            u[i] = U[dofs[i]];
        }

        Vector u_local = element->transformation_matrix() * u;
        Vector f_local = element->local_stiffness() * u_local;

        std::cout << "Element " << e_id++ << "\n";
        std::cout << "  N1 = " << f_local[0]
                  << ", V1 = " << f_local[1]
                  << ", M1 = " << f_local[2] << "\n";

        std::cout << "  N2 = " << f_local[3]
                  << ", V2 = " << f_local[4]
                  << ", M2 = " << f_local[5] << "\n";
    }
}


// Later change node indices from the connectivity
void PostProcessor::export_vtk(const std::string& filename) const {
    std::ofstream file(filename);

    if (!file) {
        std::cerr << "Error opening file\n";
        return;
    }

    const auto& nodes = model_.mesh().nodes();
    const auto& elements = model_.mesh().elements();
    const auto& U = model_.displacements();

    const int n_points = nodes.size();
    const int n_elements = elements.size();

    file << "# vtk DataFile Version 3.0\n";
    file << "Beam FEM\n";
    file << "ASCII\n";
    file << "DATASET POLYDATA\n";

    // Original geometry
    file << "POINTS " << n_points << " float\n";
    for (const auto& node : nodes) {
        file << node->x() << " "
             << node->y() << " 0.0\n";
    }

    // Connectivity 
    file << "\nLINES " << n_elements << " " << 3 * n_elements << "\n";

    for (const auto& element : elements) {
        auto [i, j] = element->node_ids();
        file << "2 " << i << " " << j << "\n";
    }

    // Displacement vector field
    file << "\nPOINT_DATA " << n_points << "\n";
    file << "VECTORS displacement float\n";
    for (const auto& node : nodes) {
        double ux = U[node->dof(DofType::UX)];
        double uy = U[node->dof(DofType::UY)];

        file << ux << " " << uy << " 0.0\n";
    }

    // Magnitude 
    file << "\nSCALARS displacement_magnitude float 1\n";
    file << "LOOKUP_TABLE default\n";
    for (const auto& node : nodes) {
        double ux = U[node->dof(DofType::UX)];
        double uy = U[node->dof(DofType::UY)];

        double mag = std::sqrt(ux*ux + uy*uy);
        file << mag << "\n";
    }

    // Rotation field
    file << "\nSCALARS rotation_z float 1\n";
    file << "LOOKUP_TABLE default\n";
    for (const auto& node : nodes) {
        double rz = U[node->dof(DofType::RZ)];
        file << rz << "\n";
    }

    file.close();
}