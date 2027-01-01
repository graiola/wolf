cmake_minimum_required(VERSION 3.16)
project(wolf_qualification_contact_truth LANGUAGES CXX)

find_package(gz_sim_vendor REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)

add_library(wolf_qualification_contact_truth SHARED contact_truth.cpp)
target_compile_features(wolf_qualification_contact_truth PRIVATE cxx_std_17)
target_link_libraries(wolf_qualification_contact_truth PRIVATE gz-sim8::gz-sim8 gz-plugin2::register)
