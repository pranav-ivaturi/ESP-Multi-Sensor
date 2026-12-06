cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
idf_build_set_property(COMPILE_OPTIONS "-mdynconfig=xtensa_esp32.so" APPEND)
idf_build_set_property(LINK_OPTIONS "-mdynconfig=xtensa_esp32.so" APPEND)
idf_build_set_property(EXTRA_CMAKE_ARGS
    "-DCMAKE_TRY_COMPILE_TARGET_TYPE=STATIC_LIBRARY"
    "-DCMAKE_C_FLAGS=-mdynconfig=xtensa_esp32.so"
    "-DCMAKE_CXX_FLAGS=-mdynconfig=xtensa_esp32.so"
    "-DCMAKE_ASM_FLAGS=-mdynconfig=xtensa_esp32.so"
    "-DCMAKE_EXE_LINKER_FLAGS=-mdynconfig=xtensa_esp32.so" APPEND)
project(bms)
