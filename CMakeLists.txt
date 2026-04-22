cmake_minimum_required(VERSION 3.10)

project(FEMSolver)

set(CMAKE_CXX_STANDARD 17)

include_directories(include)

add_executable(app
    src/Main.cpp
    src/Node.cpp
    src/Matrix.cpp
    src/Vector.cpp
    src/EulerBernoulliBeamElement.cpp
    src/Mesh.cpp
    src/PrescribedDof.cpp
    src/NodalLoad.cpp
    src/Model.cpp
    src/LinearSystemSolver.cpp
    src/PostProcessor.cpp

)