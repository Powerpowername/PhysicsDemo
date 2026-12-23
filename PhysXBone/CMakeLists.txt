cmake_minimum_required(VERSION 3.20)
project(PhysXBone LANGUAGES CXX)

add_executable(PhysXBone
    src/main.cpp
    src/NpScene.cpp
    src/ScScene.cpp
    src/ScNPhaseCore.cpp
    src/BpAABBManager.cpp
    src/PxcNpBatch.cpp
    src/GuPCMContactBoxBox.cpp)
target_compile_features(PhysXBone PRIVATE cxx_std_17)
