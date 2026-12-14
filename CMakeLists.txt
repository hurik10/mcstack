cmake_minimum_required(VERSION 3.25)
project(mcstack VERSION 0.1.0 LANGUAGES CXX)

# Language standard for every target in this project
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Writes compile_commands.json so clangd and clang-tidy understand the project
set(CMAKE_EXPORT_COMPILE_COMM   ANDS ON)

# Warning helper and sanitizer option
include(cmake/ProjectOptions.cmake)

# Adds the BUILD_TESTING option (ON by default) and enables ctest
include(CTest)

add_subdirectory(core)
add_subdirectory(app)

if(BUILD_TESTING)
  add_subdirectory(tests)
endif()
