# SPDX-License-Identifier: GPL-3.0-or-later
cmake_minimum_required(VERSION 3.20)
project(mdk-xocn LANGUAGES CXX)

if(WIN32)
    if(NOT MSVC OR NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
        message(FATAL_ERROR "The Sony X-OCN reader uses the Windows x64 Sony RAW SDK ABI.")
    endif()
elseif(NOT APPLE)
    message(FATAL_ERROR "The Sony X-OCN reader uses the Sony RAW SDK for Windows x64 or macOS.")
endif()

set(MDK_SDK "" CACHE PATH "MDK SDK with its matching ABI headers installed")
list(APPEND CMAKE_MODULE_PATH "${MDK_SDK}/lib/cmake")
find_package(MDK REQUIRED)
setup_mdk_plugin(mdk-xocn)
target_sources(mdk-xocn PRIVATE Reader.cpp)
target_compile_features(mdk-xocn PRIVATE cxx_std_23)
if(WIN32)
    target_sources(mdk-xocn PRIVATE mdk-xocn.def)
    target_compile_definitions(mdk-xocn PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
    # GetFileVersionInfoW, to tell Sony RAW SDK 6 from older copies other applications install
    target_link_libraries(mdk-xocn PRIVATE version)
else()
    # libmdk-xocn.dylib in mdk.framework/Versions/A beside libmdk-crm, where MDK looks for "mdk-xocn".
    # It ships as built: only setup_mdk_plugin's @loader_path entries, not the build machine's SDK path.
    set_target_properties(mdk-xocn PROPERTIES PREFIX "lib" SUFFIX ".dylib" BUILD_WITH_INSTALL_RPATH ON)
endif()
