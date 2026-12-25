# tools/fsm_test/CMakeLists.txt
# Host-only FSM golden table test — does NOT require the Pico SDK or ARM toolchain.
#
# Usage (from project root, requires a native C compiler in PATH):
#   mkdir build_host && cd build_host
#   cmake .. -DCMAKE_BUILD_TYPE=Debug -DFSM_TEST_HOST=ON
#   make fsm_golden_test fsm_audit_test fsm_dispatch_test fsm_detect_test core1_sim_test
#   cd ../tools/fsm_test && ./fsm_golden_test && ./fsm_audit_test && ./fsm_dispatch_test && ./fsm_detect_test && ./core1_sim_test
#
# Or compile directly without CMake (Linux/macOS/WSL/Git Bash):
#   cd tools/fsm_test
#   gcc -Wall -Wextra -o test_golden test_fsm_golden.c && ./test_golden
#   gcc -Wall -Wextra -Istubs -I../../headers -I../../lib/tmc2209 -o test_audit test_fsm_audit.c -lm && ./test_audit
#   gcc -Wall -Wextra -Istubs -I../../headers -I../../lib/tmc2209 -o test_dispatch test_fsm_dispatch.c -lm && ./test_dispatch
#   test_fsm_detect.c y test_core1_sim.c: el comando está en el encabezado de cada uno
#
# The target is excluded from the default build so it never interferes
# with the Pico cross-compilation.

cmake_minimum_required(VERSION 3.13)

if(DEFINED FSM_TEST_HOST AND FSM_TEST_HOST)
    project(fsm_golden_test C)

    add_executable(fsm_golden_test
        test_fsm_golden.c
    )

    target_include_directories(fsm_golden_test PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
    )

    target_compile_options(fsm_golden_test PRIVATE
        -Wall -Wextra -Wpedantic
    )

    # Cobertura, comportamiento y detectores: compilan src/fsm_table.c y src/fsm_detect.c
    foreach(name audit dispatch detect)
        add_executable(fsm_${name}_test test_fsm_${name}.c)

        target_include_directories(fsm_${name}_test PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/stubs
            ${CMAKE_CURRENT_SOURCE_DIR}/../../headers
            ${CMAKE_CURRENT_SOURCE_DIR}/../../lib/tmc2209
        )

        target_compile_options(fsm_${name}_test PRIVATE -Wall -Wextra)
        target_link_libraries(fsm_${name}_test PRIVATE m)
    endforeach()

    # Core 1 completo con motor, encoder y sensores simulados
    set(FW ${CMAKE_CURRENT_SOURCE_DIR}/../..)
    add_executable(core1_sim_test test_core1_sim.c
        ${FW}/src/core1_main.c ${FW}/src/fsm_table.c ${FW}/src/fsm_detect.c
        ${FW}/src/closed_loop.c ${FW}/src/encoder_watch.c ${FW}/src/crosscore_logger.c
    )
    target_include_directories(core1_sim_test PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/stubs ${FW}/headers ${FW}/lib/tmc2209
    )
    target_compile_definitions(core1_sim_test PRIVATE ENABLE_FSM_TABLE)
    target_link_libraries(core1_sim_test PRIVATE m)

    # El mismo Core 1, manejado paso a paso desde tools/fsm_gen/fsm_editor.py
    add_executable(core1_live core1_live.c
        ${FW}/src/cmd_dispatcher.c ${FW}/src/cmd_gate.c ${FW}/src/crosscore_cmd.c
        ${FW}/src/syringe_pump_api.c
        ${FW}/src/fsm_table.c ${FW}/src/fsm_detect.c
        ${FW}/src/closed_loop.c ${FW}/src/encoder_watch.c ${FW}/src/crosscore_logger.c
    )
    target_include_directories(core1_live PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/stubs ${FW}/headers ${FW}/lib/tmc2209
    )
    target_compile_definitions(core1_live PRIVATE ENABLE_FSM_TABLE)
    target_link_libraries(core1_live PRIVATE m)

    set_target_properties(fsm_golden_test fsm_audit_test fsm_dispatch_test fsm_detect_test core1_sim_test core1_live PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    )
endif()
