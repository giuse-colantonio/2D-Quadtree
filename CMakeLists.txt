cmake_minimum_required(VERSION 3.16)
project(quadtree_test)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(glm REQUIRED)

add_executable(test_quadtree test_quadtree.cpp)
target_link_libraries(test_quadtree PRIVATE glm::glm)
