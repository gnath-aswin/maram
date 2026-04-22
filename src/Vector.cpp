#include "Vector.hpp"
#include <iostream>

Vector::Vector(int size, double value)
    : data_(size, value) {}

int Vector::size() const {
    return static_cast<int>(data_.size());
}

double& Vector::operator[](int i) {
    return data_.at(i);
}

const double& Vector::operator[](int i) const {
    return data_.at(i);
}

void Vector::print(const std::string& title) const {
    std::cout << title << '\n';
    for (int i = 0; i < size(); ++i) {
        std::cout << "  [" << i << "] = " << data_[i] << '\n';
    }
}

void Vector::set_zero(){
    for (auto& val : data_) {
        val = 0.0;
    }
}