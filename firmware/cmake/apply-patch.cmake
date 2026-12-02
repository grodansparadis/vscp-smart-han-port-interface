# Apply a patch to the current directory unless it is already applied.
# Used as a FetchContent PATCH_COMMAND, so re-configuring is safe.
#
#   cmake -DPATCH_FILE=/path/to/file.patch -P apply-patch.cmake

find_package(Git REQUIRED)

execute_process(
  COMMAND ${GIT_EXECUTABLE} apply --reverse --check "${PATCH_FILE}"
  RESULT_VARIABLE already_applied
  OUTPUT_QUIET ERROR_QUIET)

if(already_applied EQUAL 0)
  message(STATUS "Patch already applied: ${PATCH_FILE}")
  return()
endif()

execute_process(
  COMMAND ${GIT_EXECUTABLE} apply "${PATCH_FILE}"
  RESULT_VARIABLE result)

if(NOT result EQUAL 0)
  message(FATAL_ERROR "Could not apply ${PATCH_FILE}. If VSCP_FIRMWARE_GIT_TAG was changed, "
                      "the patch may no longer be needed: remove it from CMakeLists.txt.")
endif()
message(STATUS "Applied patch: ${PATCH_FILE}")
