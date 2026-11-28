# Records a scripted headless flight, replays the recording, and requires byte-identical telemetry.
execute_process(
    COMMAND ${EXE} --headless --duration=40 --script=maneuver --alt=4200 --tas=200
            --record=${OUT_DIR}/replay.hdrec --log=${OUT_DIR}/replay_rec.csv
    RESULT_VARIABLE RC)
if(NOT RC EQUAL 0)
    message(FATAL_ERROR "recording run failed with exit code ${RC}")
endif()
# Different CLI initial conditions on purpose: the replay must take them from the file.
execute_process(
    COMMAND ${EXE} --headless --duration=1 --replay=${OUT_DIR}/replay.hdrec --log=${OUT_DIR}/replay_play.csv
    RESULT_VARIABLE RC)
if(NOT RC EQUAL 0)
    message(FATAL_ERROR "replay run failed with exit code ${RC}")
endif()
execute_process(
    COMMAND ${CMAKE_COMMAND} -E compare_files ${OUT_DIR}/replay_rec.csv ${OUT_DIR}/replay_play.csv
    RESULT_VARIABLE DIFF)
if(NOT DIFF EQUAL 0)
    message(FATAL_ERROR "replay diverged from the recorded flight")
endif()
