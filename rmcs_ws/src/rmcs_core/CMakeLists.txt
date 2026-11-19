cmake_minimum_required(VERSION 3.24)
project(rmcs_core)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -std=c11")
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-packed-bitfield-compat")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-O2 -Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

include(FetchContent)
set(BUILD_STATIC_LIBRMCS ON CACHE BOOL "Build static librmcs SDK" FORCE)
option(RMCS_ENABLE_EVK_ETHERCAT "Build EVK EtherCAT hardware using librmcs" OFF)
if(RMCS_ENABLE_EVK_ETHERCAT)
    set(LIBRMCS_ENABLE_ETHERCAT ON CACHE BOOL "Enable librmcs EtherCAT backend" FORCE)
endif()
FetchContent_Declare(
    librmcs
    URL https://github.com/Alliance-Algorithm/librmcs/releases/download/v3.3.0b1/librmcs-sdk-src-3.3.0-beta.1-debug.zip
    URL_HASH SHA256=446d632b23b652dd309f35075ef90928dee89f42e8ec71417fa2439445e0b4ff
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_MakeAvailable(librmcs)
FetchContent_Declare(soem
    GIT_REPOSITORY https://github.com/OpenEtherCATsociety/SOEM.git
    GIT_TAG abbf0d42e38d6cfbaa4c1e9e8e07ace651c386fd
    SOURCE_SUBDIR rmcs-unused)
set(BUILD_TESTS OFF CACHE BOOL "Disable upstream SOEM tools" FORCE)
FetchContent_MakeAvailable(soem)
file(GLOB SOEM_SOURCES "${soem_SOURCE_DIR}/soem/*.c" "${soem_SOURCE_DIR}/oshw/linux/*.c")
add_library(soem STATIC ${SOEM_SOURCES} "${soem_SOURCE_DIR}/osal/linux/osal.c")
set_target_properties(soem PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(soem PUBLIC pthread rt)
target_compile_definitions(soem PRIVATE _GNU_SOURCE)
target_compile_options(soem PRIVATE -Wno-error -Wno-pedantic)
target_include_directories(soem PUBLIC "${soem_SOURCE_DIR}/soem" "${soem_SOURCE_DIR}/osal"
    "${soem_SOURCE_DIR}/osal/linux" "${soem_SOURCE_DIR}/oshw/linux")
find_package(std_srvs REQUIRED)

file(GLOB_RECURSE PROJECT_SOURCE CONFIGURE_DEPENDS
    ${PROJECT_SOURCE_DIR}/src/*.cpp
    ${PROJECT_SOURCE_DIR}/src/*.c
)
if(NOT RMCS_ENABLE_EVK_ETHERCAT)
    list(FILTER PROJECT_SOURCE EXCLUDE REGEX "/hardware/evk_ecat\\.cpp$")
endif()

ament_auto_add_library(
    ${PROJECT_NAME} SHARED
    ${PROJECT_SOURCE}
)

include_directories(${PROJECT_SOURCE_DIR}/include)
include_directories(${PROJECT_SOURCE_DIR}/src)
target_link_libraries(${PROJECT_NAME} librmcs-sdk)
target_link_libraries(${PROJECT_NAME} soem)
ament_target_dependencies(${PROJECT_NAME} std_srvs)

pluginlib_export_plugin_description_file(rmcs_executor plugins.xml)
if(RMCS_ENABLE_EVK_ETHERCAT)
    pluginlib_export_plugin_description_file(rmcs_executor evk_plugins.xml)
endif()

ament_auto_package()
