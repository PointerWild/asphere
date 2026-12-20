cmake_minimum_required(VERSION 3.16)
project(Project_Code_A_R02 VERSION 0.2.3 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(project_a_core
    src/config.cpp
    src/publication.cpp
    src/sha256.cpp
    src/coordinate_system.cpp
    src/kinematics.cpp
    src/r01_geometry.cpp
    src/run_evidence.cpp
    src/asphere.cpp
    src/trajectory.cpp
    src/gcode_writer.cpp
    src/r02_gcode_writer.cpp
    src/cfg02_xzb.cpp
    src/gcode_parser.cpp
    src/gcode_postprocessor.cpp
    src/verification.cpp
    src/output.cpp
    src/gm5_postprocessor.cpp
    src/simulation_engine.cpp
)
target_include_directories(project_a_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(project_a_core PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall;-Wextra;-Wpedantic;-Werror;-fno-fast-math;-ffp-contract=off>
)

add_executable(project_code_a src/main.cpp)
target_link_libraries(project_code_a PRIVATE project_a_core)
target_compile_options(project_code_a PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall;-Wextra;-Wpedantic;-Werror;-fno-fast-math;-ffp-contract=off>
)

include(CTest)
if(BUILD_TESTING)
add_executable(project_a_tests tests/test_main.cpp)
target_link_libraries(project_a_tests PRIVATE project_a_core)
target_compile_definitions(project_a_tests PRIVATE PROJECT_A_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_options(project_a_tests PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall;-Wextra;-Wpedantic;-Werror;-fno-fast-math;-ffp-contract=off>
)
add_test(NAME project_a_unit_tests COMMAND project_a_tests)
add_test(NAME project_a_fail_closed_cli COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_fail_closed.sh $<TARGET_FILE:project_code_a> ${CMAKE_CURRENT_SOURCE_DIR}/config/legacy/customer_part_a.ini)

add_executable(project_a_r02_tests tests/test_r02.cpp)
target_link_libraries(project_a_r02_tests PRIVATE project_a_core)
target_compile_options(project_a_r02_tests PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall;-Wextra;-Wpedantic;-Werror;-fno-fast-math;-ffp-contract=off>)
add_test(NAME project_a_r02_unit_tests COMMAND project_a_r02_tests
    ${CMAKE_CURRENT_SOURCE_DIR}/config/legacy/customer_r02.ini
    ${CMAKE_CURRENT_SOURCE_DIR}/config/legacy/customer_r02_polish_requested.ini)
add_test(NAME project_a_r02_fail_closed_cli COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_r02_cli.sh
    $<TARGET_FILE:project_code_a> ${CMAKE_CURRENT_SOURCE_DIR}/config/legacy/customer_r02.ini
    ${CMAKE_CURRENT_SOURCE_DIR}/config/legacy/customer_r02_polish_requested.ini)

add_executable(project_a_cfg01_tests tests/test_cfg01.cpp)
target_link_libraries(project_a_cfg01_tests PRIVATE project_a_core)
target_compile_options(project_a_cfg01_tests PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall;-Wextra;-Wpedantic;-Werror;-fno-fast-math;-ffp-contract=off>)
add_test(NAME project_a_cfg01_unit_tests COMMAND project_a_cfg01_tests ${CMAKE_CURRENT_SOURCE_DIR}/config/examples/virtual.ini)

# Python standard-library independent numerical check; not a runtime dependency.
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
    add_test(NAME project_a_cfg01_cli COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_cfg01_cli.py $<TARGET_FILE:project_code_a> ${CMAKE_CURRENT_SOURCE_DIR})
    add_test(NAME project_a_r02_independent_reference COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/python/independent_r02.py --root ${CMAKE_CURRENT_SOURCE_DIR}
        --binary $<TARGET_FILE:project_code_a>)
endif()

endif() # BUILD_TESTING
if(BUILD_TESTING AND Python3_Interpreter_FOUND)
    add_test(NAME project_a_cfg02_candidate_cli COMMAND ${Python3_EXECUTABLE} -B ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_cfg02_cli.py $<TARGET_FILE:project_code_a> ${CMAKE_CURRENT_SOURCE_DIR})
endif()
if(BUILD_TESTING AND Python3_Interpreter_FOUND)
    add_test(NAME project_a_cfg02_contract COMMAND ${Python3_EXECUTABLE} -B ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_cfg02_contract.py $<TARGET_FILE:project_code_a> ${CMAKE_CURRENT_SOURCE_DIR})
endif()

if(BUILD_TESTING AND Python3_Interpreter_FOUND AND UNIX)
    # Faults are compiled exclusively into an isolated test driver.
    add_executable(cfg03_fault_driver src/main.cpp src/publication.cpp)
    target_compile_definitions(cfg03_fault_driver PRIVATE CFG03_TEST_FAULTS)
    target_compile_options(cfg03_fault_driver PRIVATE -fno-fast-math -ffp-contract=off)
    target_link_libraries(cfg03_fault_driver PRIVATE project_a_core)
    add_test(NAME cfg03_publication COMMAND ${Python3_EXECUTABLE} -B
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_publication.py
        $<TARGET_FILE:project_code_a> $<TARGET_FILE:cfg03_fault_driver> ${CMAKE_CURRENT_SOURCE_DIR})
endif()
if(BUILD_TESTING)
    add_executable(cfg03_boundary tests/test_boundaries.cpp)
    target_link_libraries(cfg03_boundary PRIVATE project_a_core)
    target_compile_options(cfg03_boundary PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-fno-fast-math;-ffp-contract=off>)
    add_test(NAME cfg03_boundary COMMAND cfg03_boundary ${CMAKE_CURRENT_SOURCE_DIR}/config/examples/b_axis.ini)
endif()
if(BUILD_TESTING AND Python3_Interpreter_FOUND)
    add_test(NAME cfg03_parameters COMMAND ${Python3_EXECUTABLE} -B
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_parameters.py
        $<TARGET_FILE:project_code_a> ${CMAKE_CURRENT_SOURCE_DIR})
endif()
