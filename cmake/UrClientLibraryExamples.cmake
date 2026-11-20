# Patch step of the downloaded ur_client_library (FetchContent): its CMakeLists.txt always adds its examples (about
# twenty executables, listed by IDEs). Comments out add_subdirectory(examples) unless KEEP_EXAMPLES, and restores it
# otherwise: switching ASSIST_UR_CLIENT_LIBRARY_EXAMPLES works on an already downloaded copy.
#   cmake -DFILE=<ur_client_library>/CMakeLists.txt -DKEEP_EXAMPLES=ON|OFF -P UrClientLibraryExamples.cmake
file(READ "${FILE}" original)
set(text "${original}")
set(disabled "# disabled by Assist (ASSIST_UR_CLIENT_LIBRARY_EXAMPLES): add_subdirectory(examples)")
if(KEEP_EXAMPLES)
    string(REPLACE "${disabled}" "add_subdirectory(examples)" text "${text}")
else()
    string(REGEX REPLACE "(^|\n)[ \t]*add_subdirectory\\(examples\\)" "\\1${disabled}" text "${text}")
endif()
if(NOT text STREQUAL original)
    file(WRITE "${FILE}" "${text}")
endif()
