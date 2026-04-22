#include "EulerBernoulliBeamElement.hpp"
#include "Matrix.hpp"
#include <cmath>
#include <stdexcept>

EulerBernoulliBeamElement::EulerBernoulliBeamElement(std::shared_ptr<Node> node1, 
                                                    std::shared_ptr<Node> node2, 
                                                    std::shared_ptr<Material> material, 
                                                    double radius)
         : node1_(std::move(node1)), node2_(std::move(node2)), material_(std::move(material)), radius_(radius){}

double EulerBernoulliBeamElement::length() const{
    const double dx = node2_->x() - node1_->x();
    const double dy = node2_->y() - node1_->y();
    return std::sqrt(dx*dx + dy*dy);
}

double EulerBernoulliBeamElement::Area() const{
    return M_PI * radius_ * radius_;
}

double EulerBernoulliBeamElement::I() const{
    return M_PI * std::pow(radius_, 4) / 4.0;
}

Matrix EulerBernoulliBeamElement::local_stiffness() const{
    const double L = length();
    if(L < 0.0){
        throw std::runtime_error("Element length must be positive");
    }

    const double EA = E() * Area();
    const double EI = E() * I();

    Matrix K(6, 6, 0.0);

    // Axial
    K(0,0) = EA / L;
    K(0,3) = -EA / L;
    K(3,0) = -EA / L;
    K(3,3) = EA / L;

    // Bending
    const double factor = EI / (L*L*L);

    K(1,1) = 12*factor;
    K(1,2) = 6*L*factor;
    K(1,4) = -12*factor;
    K(1,5) = 6*L*factor;

    K(2,1) = 6*L*factor;
    K(2,2) = 4*L*L*factor;
    K(2,4) = -6*L*factor;
    K(2,5) = 2*L*L*factor;

    K(4,1) = -12*factor;
    K(4,2) = -6*L*factor;
    K(4,4) = 12*factor;
    K(4,5) = -6*L*factor;

    K(5,1) = 6*L*factor;
    K(5,2) = 2*L*L*factor;
    K(5,4) = -6*L*factor;
    K(5,5) = 4*L*L*factor;

    return K;
}

Matrix EulerBernoulliBeamElement::transformation_matrix() const{
    const double dx = node2_->x() - node1_->x();
    const double dy = node2_->y() - node1_->y();
    const double L = std::sqrt(dx*dx + dy*dy);

    const double c = dx / L;
    const double s = dy / L; 

    Matrix T(6, 6, 0.0);

    // Node 1
    T(0,0) =  c;  T(0,1) = s;
    T(1,0) = -s;  T(1,1) = c;
    T(2,2) = 1.0;

    // Node 2
    T(3,3) =  c;  T(3,4) = s;
    T(4,3) = -s;  T(4,4) = c;
    T(5,5) = 1.0;

    return T;
}

Matrix EulerBernoulliBeamElement::global_stiffness() const {
    Matrix Ke_local = local_stiffness();
    Matrix T = transformation_matrix();

    return T.transpose() * Ke_local * T;
}

std::vector<int> EulerBernoulliBeamElement::dof_indices() const {
    return {
        node1_->dof(DofType::UX),
        node1_->dof(DofType::UY),
        node1_->dof(DofType::RZ),
        node2_->dof(DofType::UX),
        node2_->dof(DofType::UY),
        node2_->dof(DofType::RZ)
    };
}
