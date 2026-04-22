#pragma once
#include <vector>
#include <string>

class Vector {
public:
    explicit Vector(int size=0, double value=0.0);

    int size() const;

    double& operator[](int i);
    const double& operator[](int i) const;

    void print(const std::string& title) const;

    void set_zero();

private:
    std::vector<double> data_;
};

