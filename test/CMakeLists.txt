# ==============================================================================
# Test CMakeLists.txt
# ==============================================================================
# Build configuration for unit tests with CMocka
#
# Test naming convention: test_<module_name>
# The test executable will automatically link against ${PROJECT_NAME} library
# ==============================================================================

# Get project name from parent scope
# This allows tests to automatically adapt when project is renamed
set(LIB_NAME ${PROJECT_NAME})

# ==============================================================================
# CMocka library
# ==============================================================================

# Build cmocka as a static library
add_library(cmocka STATIC
    ${CMAKE_SOURCE_DIR}/external/cmocka/src/cmocka.c
)

target_include_directories(cmocka
    PUBLIC
        ${CMAKE_SOURCE_DIR}/external/cmocka/include
)

# cmocka.c expects a generated config.h (HAVE_* macros). We detect the same
# features here and pass them as compile definitions instead, so only the
# vendored files in external/cmocka/ are needed (see update-cmocka.cmake).
include(CheckIncludeFile)
include(CheckSymbolExists)
include(CheckCSourceCompiles)

check_include_file(signal.h HAVE_SIGNAL_H)
check_include_file(malloc.h HAVE_MALLOC_H)
check_include_file(inttypes.h HAVE_INTTYPES_H)
check_include_file(strings.h HAVE_STRINGS_H)
check_symbol_exists(siglongjmp setjmp.h HAVE_SIGLONGJMP)
check_symbol_exists(strsignal string.h HAVE_STRSIGNAL)
check_symbol_exists(CLOCK_REALTIME time.h HAVE_CLOCK_REALTIME)
check_c_source_compiles("#include <time.h>\nint main(void){struct timespec t; (void)t; return 0;}" HAVE_STRUCT_TIMESPEC)
check_c_source_compiles("__thread int v; int main(void){return v;}" HAVE_GCC_THREAD_LOCAL_STORAGE)

foreach(CMOCKA_FEATURE
    HAVE_SIGNAL_H HAVE_MALLOC_H HAVE_INTTYPES_H HAVE_STRINGS_H HAVE_SIGLONGJMP
    HAVE_STRSIGNAL HAVE_CLOCK_REALTIME HAVE_STRUCT_TIMESPEC HAVE_GCC_THREAD_LOCAL_STORAGE)
    if(${CMOCKA_FEATURE})
        target_compile_definitions(cmocka PRIVATE ${CMOCKA_FEATURE}=1)
    endif()
endforeach()

# Disable warnings for cmocka (third-party code)
target_compile_options(cmocka PRIVATE
    -w  # Disable all warnings
)

# ==============================================================================
# Test executables
# ==============================================================================
# NOTE: Test executable naming convention: test_<module_name>
# After renaming library, update this section or use rename-library.ps1 script
#
# The tests are built twice from the same sources:
#   test_<module>      links the library as configured in cfg/ (resolution 1e-7 degrees)
#   test_<module>_e9   links a second build of the library sources with resolution 1e-9 degrees

set(TEST_MODULE_NAME "ag_geo_coord")

set(TEST_SOURCES
    unit/test_${TEST_MODULE_NAME}.c
    unit/test_ag_geo_frame.c
    unit/test_ag_geo_line.c
    unit/test_ag_geo_area.c
)

# The library sources again, with the other resolution
get_target_property(LIB_SOURCE_DIR ${LIB_NAME} SOURCE_DIR)
get_target_property(LIB_SOURCES ${LIB_NAME} SOURCES)
set(LIB_E9_SOURCES "")
foreach(LIB_SOURCE ${LIB_SOURCES})
    if(LIB_SOURCE MATCHES "\\.c$")
        list(APPEND LIB_E9_SOURCES "${LIB_SOURCE_DIR}/${LIB_SOURCE}")
    endif()
endforeach()

add_library(${LIB_NAME}_e9 STATIC ${LIB_E9_SOURCES})
target_compile_definitions(${LIB_NAME}_e9 PUBLIC AG_GEO_COORD_RESOLUTION=9)
target_include_directories(${LIB_NAME}_e9
    PUBLIC
        $<TARGET_PROPERTY:${LIB_NAME},INTERFACE_INCLUDE_DIRECTORIES>
    PRIVATE
        ${LIB_SOURCE_DIR}/src/private
)
target_link_libraries(${LIB_NAME}_e9 PUBLIC ag_fixedpoint)
target_compile_options(${LIB_NAME}_e9 PRIVATE -Wall -Wextra -Wpedantic -Wformat=2 -Wno-unused-parameter)
if(ENABLE_COVERAGE)
    target_compile_options(${LIB_NAME}_e9 PRIVATE --coverage)
    target_link_options(${LIB_NAME}_e9 PRIVATE --coverage)
endif()

# The reference values of some tests come from the C math library (a separate library on Linux)
find_library(MATH_LIBRARY m)

set(TEST_TARGETS "")
foreach(TEST_VARIANT "" "_e9")
    set(TEST_TARGET test_${TEST_MODULE_NAME}${TEST_VARIANT})
    list(APPEND TEST_TARGETS ${TEST_TARGET})

    add_executable(${TEST_TARGET} ${TEST_SOURCES})

    target_link_libraries(${TEST_TARGET}
        PRIVATE
            ${LIB_NAME}${TEST_VARIANT}  # Uses project name automatically
            cmocka
    )
    if(MATH_LIBRARY)
        target_link_libraries(${TEST_TARGET} PRIVATE ${MATH_LIBRARY})
    endif()

    target_include_directories(${TEST_TARGET}
        PRIVATE
            ${CMAKE_SOURCE_DIR}/mylib/include
            ${CMAKE_SOURCE_DIR}/mylib/src/private  # the tests check the internal constants
            ${CMAKE_SOURCE_DIR}/test/unit
    )

    target_compile_options(${TEST_TARGET} PRIVATE -Wall -Wextra -Wpedantic)

    if(MINGW)
        # Avoid picking a different libwinpthread-1.dll from PATH when the test is run
        # outside the toolchain shell (cmocka's TLS/clock support depends on winpthreads)
        target_link_options(${TEST_TARGET} PRIVATE -static)
    endif()

    # Code coverage for tests
    if(ENABLE_COVERAGE)
        target_compile_options(${TEST_TARGET} PRIVATE --coverage)
        target_link_options(${TEST_TARGET} PRIVATE --coverage)
    endif()

    # Register test with CTest
    add_test(
        NAME ${TEST_TARGET}
        COMMAND ${TEST_TARGET}
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )

    set_tests_properties(${TEST_TARGET} PROPERTIES
        TIMEOUT 30
        LABELS "unit;${TEST_MODULE_NAME}"
    )
endforeach()

# ==============================================================================
# Custom test targets
# ==============================================================================

# Custom target: run all tests with verbose output
add_custom_target(check
    COMMAND ${CMAKE_CTEST_COMMAND} --verbose --output-on-failure
    DEPENDS ${TEST_TARGETS}
    COMMENT "Running all unit tests..."
)

# Custom target: run tests with coverage
if(ENABLE_COVERAGE)
    find_program(GCOV_EXECUTABLE gcov)
    find_program(LCOV_EXECUTABLE lcov)
    find_program(GENHTML_EXECUTABLE genhtml)
    
    if(GCOV_EXECUTABLE AND LCOV_EXECUTABLE AND GENHTML_EXECUTABLE)
        add_custom_target(coverage
            COMMAND ${CMAKE_COMMAND} -E echo "Running tests for coverage..."
            COMMAND ${CMAKE_CTEST_COMMAND} --output-on-failure
            COMMAND ${CMAKE_COMMAND} -E echo "Generating coverage report..."
            COMMAND ${LCOV_EXECUTABLE} --capture --directory . --output-file coverage.info
            COMMAND ${LCOV_EXECUTABLE} --remove coverage.info '/usr/*' '*/external/*' '*/test/*' --output-file coverage_filtered.info
            COMMAND ${GENHTML_EXECUTABLE} coverage_filtered.info --output-directory coverage_html
            COMMAND ${CMAKE_COMMAND} -E echo "Coverage report generated in: coverage_html/index.html"
            WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
            DEPENDS ${TEST_TARGETS}
            COMMENT "Generating code coverage report..."
        )
        message(STATUS "Coverage target available: make coverage")
    else()
        message(WARNING "Coverage tools not found (gcov, lcov, genhtml)")
    endif()
endif()

# ==============================================================================
# Test summary
# ==============================================================================

message(STATUS "")
message(STATUS "Test configuration:")
message(STATUS "  Test executables: ${CMAKE_RUNTIME_OUTPUT_DIRECTORY}")
message(STATUS "  CMocka version:   stub (replace with full version)")
message(STATUS "")
