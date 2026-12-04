cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

idf_build_set_property(EXTRA_CMAKE_ARGS "-DCMAKE_C_FLAGS=-mdynconfig=xtensa_esp32.so" APPEND)
idf_build_set_property(EXTRA_CMAKE_ARGS "-DCMAKE_CXX_FLAGS=-mdynconfig=xtensa_esp32.so" APPEND)
idf_build_set_property(EXTRA_CMAKE_ARGS "-DCMAKE_ASM_FLAGS=-mdynconfig=xtensa_esp32.so" APPEND)
idf_build_set_property(EXTRA_CMAKE_ARGS "-DCMAKE_EXE_LINKER_FLAGS=-mdynconfig=xtensa_esp32.so" APPEND)

project(esp_slave4)
