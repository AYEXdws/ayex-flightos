cmake_minimum_required(VERSION 3.20)
project(ayex_vtol_flightos VERSION 0.5.3 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(AYEX_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

add_library(ayex_flight_core
    src/flightos.cpp
    src/scenario_runner.cpp
    src/transition.cpp
    src/hybrid.cpp
    src/hybrid_scenario.cpp
)
target_include_directories(ayex_flight_core PUBLIC include)
set_target_properties(ayex_flight_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(ayex_flight_bridge SHARED src/flight_bridge_c.cpp)
target_link_libraries(ayex_flight_bridge PRIVATE ayex_flight_core)
target_include_directories(ayex_flight_bridge PUBLIC include)
target_compile_definitions(ayex_flight_bridge PRIVATE AYEX_FLIGHT_BRIDGE_BUILD)
set_target_properties(ayex_flight_bridge PROPERTIES
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN YES)

if(AYEX_ENABLE_SANITIZERS AND NOT MSVC)
    target_compile_options(ayex_flight_core PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(ayex_flight_core PUBLIC -fsanitize=address,undefined)
    # The C ABI is a shared library. Propagate the runtime link requirement to
    # executables that load it so libasan is initialized before the instrumented
    # shared object (otherwise ASan rejects the process at startup).
    target_compile_options(ayex_flight_bridge PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(ayex_flight_bridge PUBLIC -fsanitize=address,undefined)
endif()

if(MSVC)
    target_compile_options(ayex_flight_core PRIVATE /W4 /permissive-)
else()
    target_compile_options(ayex_flight_core PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wshadow)
endif()

add_executable(ayex_vtol_sim apps/sim_main.cpp)
target_link_libraries(ayex_vtol_sim PRIVATE ayex_flight_core)

add_executable(ayex_core_tests tests/core_tests.cpp)
target_link_libraries(ayex_core_tests PRIVATE ayex_flight_core)

add_executable(ayex_transition_sim apps/transition_sim_main.cpp)
target_link_libraries(ayex_transition_sim PRIVATE ayex_flight_core)

add_executable(ayex_hybrid_sim apps/hybrid_sim_main.cpp)
target_link_libraries(ayex_hybrid_sim PRIVATE ayex_flight_core)

add_executable(ayex_hybrid_monte_carlo apps/hybrid_monte_carlo_main.cpp)
target_link_libraries(ayex_hybrid_monte_carlo PRIVATE ayex_flight_core)

add_executable(ayex_transition_tests tests/transition_tests.cpp)
target_link_libraries(ayex_transition_tests PRIVATE ayex_flight_core)

add_executable(ayex_hybrid_tests tests/hybrid_tests.cpp)
target_link_libraries(ayex_hybrid_tests PRIVATE ayex_flight_core)

add_executable(ayex_bridge_tests tests/bridge_tests.cpp)
target_link_libraries(ayex_bridge_tests PRIVATE ayex_flight_bridge)

enable_testing()
add_test(NAME ayex_core_tests COMMAND ayex_core_tests)
add_test(NAME ayex_transition_tests COMMAND ayex_transition_tests)
add_test(NAME ayex_hybrid_tests COMMAND ayex_hybrid_tests)
add_test(NAME ayex_bridge_tests COMMAND ayex_bridge_tests)

find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND AND NOT AYEX_ENABLE_SANITIZERS)
    add_test(
        NAME ayex_python_bridge_layout
        COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_SOURCE_DIR}/independent_validation/test_bridge_layout.py
            --library $<TARGET_FILE:ayex_flight_bridge>)
    add_test(
        NAME ayex_independent_plant_hygiene
        COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_SOURCE_DIR}/independent_validation/test_independent_plant.py)
    set_tests_properties(
        ayex_independent_plant_hygiene
        PROPERTIES WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}/independent_validation)
endif()
