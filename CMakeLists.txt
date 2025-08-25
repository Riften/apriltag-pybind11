cmake_minimum_required(VERSION 3.16)

project(apriltag_pybind11 LANGUAGES C CXX)

option(APRILTAG_BUILD_EXAMPLES "Build apriltag upstream examples" OFF)
option(APRILTAG_BUILD_TESTS "Build apriltag upstream tests" OFF)
option(BUILD_SHARED_LIBS "Build shared libs" ON)

set(CMAKE_C_STANDARD 99)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(BUILD_PYTHON_WRAPPER OFF CACHE BOOL "Disable upstream C Python wrapper" FORCE)
add_subdirectory(apriltag)

# We only need the apriltag library target (named apriltag) from the subdir.

find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module NumPy)
find_package(pybind11 QUIET)
if(NOT pybind11_FOUND)
	message(STATUS "pybind11 not found via find_package; using FetchContent")
	include(FetchContent)
	FetchContent_Declare(
		pybind11
		GIT_REPOSITORY https://github.com/pybind/pybind11.git
		GIT_TAG v2.12.0
	)
	FetchContent_MakeAvailable(pybind11)
endif()

# Avoid conflicting with upstream C library target name 'apriltag'
pybind11_add_module(apriltag_py
	python_binding/pybind11_module.cpp
)
set_target_properties(apriltag_py PROPERTIES OUTPUT_NAME apriltag)
target_link_libraries(apriltag_py PRIVATE apriltag Python3::NumPy)
target_include_directories(apriltag_py PRIVATE
	${Python3_NumPy_INCLUDE_DIRS}
	${CMAKE_CURRENT_SOURCE_DIR}/apriltag
)

if(Python3_SITEARCH)
	set(_PY_INSTALL_DIR ${Python3_SITEARCH})
elseif(Python3_SITELIB)
	set(_PY_INSTALL_DIR ${Python3_SITELIB})
else()
	set(_PY_INSTALL_DIR lib)
endif()



install(TARGETS apriltag_py
	LIBRARY DESTINATION ${_PY_INSTALL_DIR}
)

if(NOT APRILTAG_BUILD_EXAMPLES)
	set_target_properties(apriltag_demo PROPERTIES EXCLUDE_FROM_ALL TRUE EXCLUDE_FROM_DEFAULT_BUILD TRUE)
endif()
if(NOT APRILTAG_BUILD_TESTS)
	# Upstream uses BUILD_TESTING variable; just don't enable.
endif()