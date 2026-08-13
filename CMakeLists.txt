cmake_minimum_required(VERSION 3.20)

project(SoilWaterAutomaton LANGUAGES CXX)

add_executable(SoilWaterAutomaton WIN32 main.cpp)
target_compile_features(SoilWaterAutomaton PRIVATE cxx_std_17)
target_compile_definitions(SoilWaterAutomaton PRIVATE UNICODE _UNICODE)
target_link_libraries(SoilWaterAutomaton PRIVATE user32 gdi32 winmm)

if (MINGW)
    # MinGW otherwise looks for the ANSI WinMain entry point by default.
    target_link_options(SoilWaterAutomaton PRIVATE -municode)
endif()
