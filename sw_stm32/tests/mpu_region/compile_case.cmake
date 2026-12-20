# Compiles SOURCE with -DCASE; EXPECTED is "ok" or a text the error must contain.
execute_process(
  COMMAND ${CXX} -std=gnu++14 -fsyntax-only -I${INCLUDE} -D${CASE} ${SOURCE}
  RESULT_VARIABLE result ERROR_VARIABLE errors)
if(EXPECTED STREQUAL "ok")
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "${CASE} should compile:\n${errors}")
  endif()
else()
  if(result EQUAL 0)
    message(FATAL_ERROR "${CASE} compiled, but MPU_REGION() should have rejected it")
  endif()
  string(FIND "${errors}" "${EXPECTED}" found)
  if(found EQUAL -1)
    message(FATAL_ERROR "${CASE} failed without \"${EXPECTED}\":\n${errors}")
  endif()
endif()
