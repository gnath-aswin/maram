#pragma once

#include "Element.hpp"
#include "Node.hpp"
#include "Material.hpp"
#include <memory>


class EulerBernoulliBeamElement : public Element {
public:
    EulerBernoulliBeamElement(std::shared_ptr<Node> node1,
                              std::shared_ptr<Node> node2,
                              std::shared_ptr<Material> material,
                              double radius);

    [[nodiscard]] double length() const override;

    [[nodiscard]] double Area() const;

    [[nodiscard]] double I() const override;

    [[nodiscard]]double E() const override {
            return material_->E();
        }

    [[nodiscard]] Matrix local_stiffness() const override;

    [[nodiscard]] Matrix transformation_matrix() const override;

    [[nodiscard]] Matrix global_stiffness() const override;

    [[nodiscard]] std::vector<int> dof_indices() const override;

    std::pair<int, int> node_ids() const override{
    return {node1_->id(), node2_->id()};
}

private:
    std::shared_ptr<Node> node1_;
    std::shared_ptr<Node> node2_;
    std::shared_ptr<Material> material_;
    double radius_{};
};