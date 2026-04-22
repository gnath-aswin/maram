#pragma once
#include <map>

enum class DofType {
    UX, UY, UZ,
    RX, RY, RZ
};

class Node {
public:
    Node(int id, double x, double y);

    int id() const;
    double x() const;
    double y() const;

    // DOF management
    void activate_dof(DofType type);
    bool has_dof(DofType type) const;

    void set_dof_index(DofType type, int index);
    int dof(DofType type) const;

private:
    int id_{};
    double x_{}, y_{};
    std::map<DofType, int> dof_indices_;
};