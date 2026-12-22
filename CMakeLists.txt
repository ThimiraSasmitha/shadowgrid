cmake_minimum_required(VERSION 3.16)
project(infiltrator CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(FetchContent)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
FetchContent_Declare(raylib
    GIT_REPOSITORY https://github.com/raysan5/raylib.git
    GIT_TAG 5.5
    GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(raylib)

add_executable(infiltrator
    src/main.cpp
    src/world/grid.cpp
    src/ai/guard.cpp
    src/core/game.cpp)
target_include_directories(infiltrator PRIVATE src)
target_link_libraries(infiltrator PRIVATE raylib)