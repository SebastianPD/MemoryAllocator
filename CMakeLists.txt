cmake_minimum_required(VERSION 3.10)
project(malloclab C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_DEBUG ${CMAKE_CURRENT_SOURCE_DIR}/output/Debug)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_RELEASE ${CMAKE_CURRENT_SOURCE_DIR}/output/Release)

add_compile_options(-Wall -O2 -m32)
add_link_options(-m32)

add_executable(mdriver
    src/mdriver.c
    src/mm.c
    src/memlib.c
    src/fsecs.c
    src/fcyc.c
    src/clock.c
    src/ftimer.c
)

target_include_directories(mdriver PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
