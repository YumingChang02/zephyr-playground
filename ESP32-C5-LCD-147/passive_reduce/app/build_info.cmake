# Runs on every build (see CMakeLists.txt) so the time and commit are never stale.
string(TIMESTAMP BUILD_TIME "%Y-%m-%d %H:%M:%S %z")
set(BUILD_GIT "unknown")
if(GIT_EXECUTABLE)
  execute_process(COMMAND ${GIT_EXECUTABLE} rev-parse --short=8 HEAD
    WORKING_DIRECTORY ${APP_DIR} OUTPUT_VARIABLE hash RESULT_VARIABLE rc
    OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
  if(rc EQUAL 0)
    set(BUILD_GIT "${hash}")
    # "-dirty": this app has changes that are not in that commit
    execute_process(COMMAND ${GIT_EXECUTABLE} status --porcelain -- .
      WORKING_DIRECTORY ${APP_DIR} OUTPUT_VARIABLE changes ERROR_QUIET)
    if(changes)
      string(APPEND BUILD_GIT "-dirty")
    endif()
  endif()
endif()
file(WRITE ${OUT} "#define BUILD_TIME \"${BUILD_TIME}\"\n#define BUILD_GIT \"${BUILD_GIT}\"\n")
message(STATUS "Build info: ${BUILD_TIME}, ${BUILD_GIT}")
