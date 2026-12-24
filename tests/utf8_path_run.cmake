# Runs a test program from a folder whose name has letters outside ASCII, two
# scripts and no single Windows code page that holds them all. The program and
# the libraries beside it are copied there; whatever it keeps beside itself
# (the GUI session test's settings) is kept under that name too.
#   cmake -DEXE=<program> -DWORK=<directory> -P utf8_path_run.cmake
set(DIR "${WORK}/José Радио")
file(REMOVE_RECURSE "${DIR}")
file(MAKE_DIRECTORY "${DIR}")
get_filename_component(FROM "${EXE}" DIRECTORY)
get_filename_component(NAME "${EXE}" NAME)
file(GLOB LIBS "${FROM}/*.dll")
file(COPY "${EXE}" ${LIBS} DESTINATION "${DIR}")
execute_process(COMMAND "${DIR}/${NAME}" WORKING_DIRECTORY "${DIR}"
                RESULT_VARIABLE RC)
if(NOT RC EQUAL 0)
    message(FATAL_ERROR "${NAME} run from '${DIR}' ended with ${RC}")
endif()
file(REMOVE_RECURSE "${DIR}")
