# Set the minimum version of CMake that can be used
cmake_minimum_required(VERSION 3.20)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)
set(CMAKE_C_COMPILER_FORCED TRUE)
set(CMAKE_CXX_COMPILER_FORCED TRUE)

# Set target definition variables required by the toolchain file
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/target.cmake)

# Set the toolchain file for cross-compilation
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/gcc-arm-none-eabi.cmake)

# Project definition
project(driver_board_software)

# Enable CMake support for ASM and C/CPP languages
enable_language(C ASM)

set(PROJECT_NAME driver_board_software)

# Create an executable object type
add_executable(${PROJECT_NAME}
  Core/Src/uartconfig.c
  Core/Src/motion.c
  Core/Src/TMC_monitor.c
  Core/Src/homing.c)

# Include additional CMake files for flags, components, and files
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/flags.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/files.cmake)

# -fcyclomatic-complexity only exists in ST's GCC (gnu-tools-for-stm32, used by the
# VS Code extension). cmake/flags.cmake is managed by CubeMX, so drop the flag here
# when building with the upstream arm-none-eabi-gcc instead.
include(CheckCCompilerFlag)
check_c_compiler_flag(-fcyclomatic-complexity HAS_FCYCLOMATIC_COMPLEXITY)
if(NOT HAS_FCYCLOMATIC_COMPLEXITY)
  get_target_property(_compile_options ${PROJECT_NAME} COMPILE_OPTIONS)
  list(REMOVE_ITEM _compile_options -fcyclomatic-complexity)
  set_target_properties(${PROJECT_NAME} PROPERTIES COMPILE_OPTIONS "${_compile_options}")
endif()

# Add sources to executable/library
target_sources(${PROJECT_NAME} PRIVATE
  # User defined sources
)

# Add include directories
target_include_directories(${PROJECT_NAME} PRIVATE
  # User defined include directories
)

# Compiler options
target_compile_options(${PROJECT_NAME} PRIVATE
  # User defined compiler options
)

# Add additional defined symbols
target_compile_definitions(${PROJECT_NAME} PRIVATE
  # Add additional defined symbols here
)

# Linker options
target_link_options(${PROJECT_NAME} PRIVATE 
  # User defined linker options
)

# Add additional linker search directories
target_link_directories(${PROJECT_NAME} PRIVATE
  # Add additional linker search directories here
)

# Add additional linker libraries
target_link_libraries(${PROJECT_NAME} PRIVATE
  # Add additional linker libraries here
)
