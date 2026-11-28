# Runs the same headless flight twice and requires byte-identical telemetry logs.
foreach(RUN a b)
    execute_process(
        COMMAND ${EXE} --headless --duration=60 --log=${OUT_DIR}/determinism_${RUN}.csv
        RESULT_VARIABLE RC)
    if(NOT RC EQUAL 0)
        message(FATAL_ERROR "headless run ${RUN} failed with exit code ${RC}")
    endif()
endforeach()
execute_process(
    COMMAND ${CMAKE_COMMAND} -E compare_files ${OUT_DIR}/determinism_a.csv ${OUT_DIR}/determinism_b.csv
    RESULT_VARIABLE DIFF)
if(NOT DIFF EQUAL 0)
    message(FATAL_ERROR "headless runs diverged: simulation is not deterministic")
endif()
