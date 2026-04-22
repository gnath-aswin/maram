#pragma once

class Material{
    public:
        explicit Material(double E):E_(E){}

        double E() const{ return E_;};

    private:
        double E_{};
};