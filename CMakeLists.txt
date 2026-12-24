cmake_minimum_required(VERSION 3.16)
project(AgIsoImplementBase VERSION 0.3.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# The virtual implement of the release has to start on a Windows without the Visual C++ runtime
if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR AND NOT DEFINED CMAKE_MSVC_RUNTIME_LIBRARY)
  set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()

# VirtualCAN is the bus of the tests, the CANlink driver connects the template to a hub or an adapter
set(CAN_DRIVER "VirtualCAN;ProemionCANlink" CACHE STRING "CAN drivers of AgIsoStack++")
include(FetchContent)
FetchContent_Declare(
  AgIsoStack
  GIT_REPOSITORY https://github.com/Open-Agriculture/AgIsoStack-plus-plus.git
  GIT_TAG 7518c62923f8c50c0eab045ce35b8e454d04ac15)
FetchContent_MakeAvailable(AgIsoStack)
find_package(Threads REQUIRED)

add_library(AgIsoImplementBase STATIC src/implement_runtime.cpp src/device_description.cpp)
target_include_directories(AgIsoImplementBase PUBLIC include)
target_link_libraries(AgIsoImplementBase PUBLIC isobus::Isobus isobus::HardwareIntegration isobus::Utility Threads::Threads)

# An ECU often builds without RTTI, so check that the base does not need it. Not linked to anything
add_library(NoRtti OBJECT src/implement_runtime.cpp src/device_description.cpp)
target_include_directories(NoRtti PRIVATE include)
target_link_libraries(NoRtti PRIVATE isobus::Isobus isobus::HardwareIntegration isobus::Utility)
target_compile_options(NoRtti PRIVATE $<IF:$<CXX_COMPILER_ID:MSVC>,/GR-,-fno-rtti>)

add_executable(TemplateMachine template/main_pc.cpp template/machine.cpp)
target_link_libraries(TemplateMachine PRIVATE AgIsoImplementBase)

enable_testing()
add_executable(ImplementTests tests/implement_tests.cpp template/machine.cpp)
target_include_directories(ImplementTests PRIVATE template src)
target_link_libraries(ImplementTests PRIVATE AgIsoImplementBase)
# Each test is a process of its own with its own virtual bus, so they can run side by side: ctest -j 8
foreach(test contract diagnostics faults vt_loss stop_button tractor_loss sections tc_values tc_sections tc_geometry
             distance simulation service screen languages auxiliary documentation ground_drive agopengps description)
  add_test(NAME ${test} COMMAND ImplementTests ${test})
  set_tests_properties(${test} PROPERTIES TIMEOUT 60)
endforeach()
