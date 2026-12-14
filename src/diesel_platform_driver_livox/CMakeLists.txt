cmake_minimum_required(VERSION 3.16)
project(diesel_platform_driver_livox VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

option(DIESEL_BUILD_DRIVER_LIVOX "Build the driver against Livox SDK2" OFF)
option(DIESEL_PLATFORM_BUILD_TESTS "Build driver unit tests" ON)
option(DIESEL_LIVOX_BUILD_TOOLS "Build Livox diagnostic tools (requires driver SDK ON)" OFF)

if(DIESEL_BUILD_DRIVER_LIVOX)
    set(DIESEL_DRIVER_LIVOX_HAS_SDK_VALUE 1)
else()
    set(DIESEL_DRIVER_LIVOX_HAS_SDK_VALUE 0)
endif()

set(DIESEL_LIVOX_SDK_PROVIDER "SYSTEM" CACHE STRING
    "Livox SDK2 provider: SYSTEM (system paths/CMAKE_PREFIX_PATH) or PREBUILT (LIVOX_SDK2_ROOT)")
set_property(CACHE DIESEL_LIVOX_SDK_PROVIDER PROPERTY STRINGS SYSTEM PREBUILT)

find_package(diesel_platform_core REQUIRED)
find_package(Threads REQUIRED)

set(DIESEL_LIVOX_CORE_SOURCES
    src/livox/lidar.cpp
    src/livox/livox_runtime.cpp
    src/livox/packet_parser.cpp
    src/livox/frame_assembler.cpp
    src/livox/config_json.cpp
    src/livox/livox_control.cpp
    src/livox/livox_async_control.cpp
    src/livox/livox_control_await.cpp
)

set(DIESEL_LIVOX_BACKEND_SOURCES
    src/livox/lidar_public_factory.cpp
)

if(DIESEL_BUILD_DRIVER_LIVOX)
    if(NOT DIESEL_LIVOX_SDK_PROVIDER STREQUAL "SYSTEM"
       AND NOT DIESEL_LIVOX_SDK_PROVIDER STREQUAL "PREBUILT")
        message(FATAL_ERROR
            "DIESEL_LIVOX_SDK_PROVIDER 只能是 SYSTEM 或 PREBUILT，"
            "当前为 ${DIESEL_LIVOX_SDK_PROVIDER}")
    endif()

    if(DIESEL_LIVOX_SDK_PROVIDER STREQUAL "PREBUILT" AND NOT LIVOX_SDK2_ROOT)
        message(FATAL_ERROR
            "DIESEL_LIVOX_SDK_PROVIDER=PREBUILT 时必须设置 LIVOX_SDK2_ROOT。")
    endif()

    list(PREPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
    find_package(LivoxSDK2 REQUIRED)

    if(DIESEL_LIVOX_SDK_PROVIDER STREQUAL "PREBUILT")
        # 避免误用系统里的另一份 SDK：头文件与库都必须位于指定前缀下。
        get_filename_component(_diesel_livox_root "${LIVOX_SDK2_ROOT}" REALPATH)
        get_filename_component(_diesel_livox_include "${LivoxSDK2_INCLUDE_DIR}" REALPATH)
        get_filename_component(_diesel_livox_library "${LivoxSDK2_LIBRARY}" REALPATH)
        string(FIND "${_diesel_livox_include}" "${_diesel_livox_root}/" _include_position)
        string(FIND "${_diesel_livox_library}" "${_diesel_livox_root}/" _library_position)
        if(NOT _include_position EQUAL 0 OR NOT _library_position EQUAL 0)
            message(FATAL_ERROR
                "PREBUILT 模式要求 SDK 位于 LIVOX_SDK2_ROOT=${LIVOX_SDK2_ROOT} 之下，"
                "实际 include=${LivoxSDK2_INCLUDE_DIR}，library=${LivoxSDK2_LIBRARY}")
        endif()
    endif()

    list(APPEND DIESEL_LIVOX_BACKEND_SOURCES src/livox/livox_api_real.cpp)
    message(STATUS "Livox SDK2 (${DIESEL_LIVOX_SDK_PROVIDER}): ${LivoxSDK2_LIBRARY}")
    message(STATUS "Livox SDK2 include: ${LivoxSDK2_INCLUDE_DIR}")
else()
    list(APPEND DIESEL_LIVOX_BACKEND_SOURCES src/livox/livox_api_stub.cpp)
    message(STATUS "Livox SDK2 未启用；驱动使用 stub（open 返回 kSdkUnavailable）")
endif()

# 核心对象：不引用 make_livox_api()，因此 mock 测试可在任何开关下不链接 SDK。
add_library(diesel_livox_core_objects OBJECT ${DIESEL_LIVOX_CORE_SOURCES})
target_include_directories(diesel_livox_core_objects
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(diesel_livox_core_objects PUBLIC diesel_platform::adapted)

# 后端对象：真实 SDK 或 stub，二选一。
add_library(diesel_livox_backend_objects OBJECT ${DIESEL_LIVOX_BACKEND_SOURCES})
target_include_directories(diesel_livox_backend_objects
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(diesel_livox_backend_objects PUBLIC diesel_platform::adapted)
if(DIESEL_BUILD_DRIVER_LIVOX)
    target_link_libraries(diesel_livox_backend_objects PRIVATE LivoxSDK2::shared)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(diesel_livox_core_objects PRIVATE -Wall -Wextra -Wpedantic)
    target_compile_options(diesel_livox_backend_objects PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_library(diesel_platform_driver_livox
    $<TARGET_OBJECTS:diesel_livox_core_objects>
    $<TARGET_OBJECTS:diesel_livox_backend_objects>
)
add_library(diesel_platform::driver_livox ALIAS diesel_platform_driver_livox)

set_target_properties(diesel_platform_driver_livox PROPERTIES
    EXPORT_NAME driver_livox
    INSTALL_RPATH_USE_LINK_PATH FALSE
)

target_include_directories(diesel_platform_driver_livox
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(diesel_platform_driver_livox
    PUBLIC diesel_platform::adapted
    PRIVATE Threads::Threads
)
if(DIESEL_BUILD_DRIVER_LIVOX)
    target_link_libraries(diesel_platform_driver_livox PRIVATE LivoxSDK2::shared)
endif()

# 描述“已安装产物”的能力：1=真实 SDK 后端，0=stub。
target_compile_definitions(diesel_platform_driver_livox
    PUBLIC DIESEL_DRIVER_LIVOX_HAS_SDK=${DIESEL_DRIVER_LIVOX_HAS_SDK_VALUE})

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(diesel_platform_driver_livox PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(DIESEL_PLATFORM_BUILD_TESTS)
    enable_testing()
    find_package(GTest REQUIRED)

    # 协议/生命周期测试：只链 core 对象 + mock，永远不依赖 SDK。
    add_executable(diesel_platform_driver_livox_tests
        test/livox/packet_parser_test.cpp
        test/livox/config_json_test.cpp
        test/livox/frame_assembler_test.cpp
        test/livox/lidar_test.cpp
        test/livox/livox_control_test.cpp
        test/livox/async_control_test.cpp
        test/livox/control_await_test.cpp
    )
    target_include_directories(diesel_platform_driver_livox_tests
        PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(diesel_platform_driver_livox_tests
        PRIVATE
            diesel_livox_core_objects
            diesel_platform::adapted
            GTest::gtest_main
            Threads::Threads)

    # 后端能力测试：OFF 断言 kSdkUnavailable，ON 只验证构造，不打开设备。
    add_executable(diesel_platform_driver_livox_backend_tests
        test/livox/backend_test.cpp
    )
    target_include_directories(diesel_platform_driver_livox_backend_tests
        PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(diesel_platform_driver_livox_backend_tests
        PRIVATE
            diesel_platform_driver_livox
            GTest::gtest_main
            Threads::Threads)

    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(diesel_platform_driver_livox_tests
            PRIVATE -Wall -Wextra -Wpedantic)
        target_compile_options(diesel_platform_driver_livox_backend_tests
            PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    include(GoogleTest)
    gtest_discover_tests(diesel_platform_driver_livox_tests)
    gtest_discover_tests(diesel_platform_driver_livox_backend_tests)
endif()

if(DIESEL_LIVOX_BUILD_TOOLS)
    if(NOT DIESEL_BUILD_DRIVER_LIVOX)
        message(FATAL_ERROR
            "DIESEL_LIVOX_BUILD_TOOLS=ON 需要同时设置 "
            "DIESEL_BUILD_DRIVER_LIVOX=ON")
    endif()

    add_executable(diesel_livox_dump apps/livox_dump.cpp)
    target_link_libraries(diesel_livox_dump PRIVATE diesel_platform_driver_livox)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(diesel_livox_dump PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    install(TARGETS diesel_livox_dump RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

    # 参数注入工具：读回 / 下发 / 再读回校验，避免手工改 JSON 后失联。
    add_executable(diesel_livox_config apps/livox_config.cpp)
    target_include_directories(diesel_livox_config PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(diesel_livox_config PRIVATE diesel_platform_driver_livox)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(diesel_livox_config PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    install(TARGETS diesel_livox_config RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

    # 一键编排：网络自举（可经 pkexec）+ 驱动启动 + 读帧健康确认。
    add_executable(diesel_lidar_up apps/lidar_up.cpp)
    # 安装后的 helper 不在 PATH 里，编译期给一个默认绝对路径；路径由 core 包
    # 导出（DIESEL_PLATFORM_NET_HELPER），这里不重复拼目录名。
    target_compile_definitions(diesel_lidar_up PRIVATE
        DIESEL_NET_HELPER_DEFAULT="${DIESEL_PLATFORM_NET_HELPER}")
    target_link_libraries(diesel_lidar_up
        PRIVATE diesel_platform_driver_livox diesel_platform::net)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(diesel_lidar_up PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    install(TARGETS diesel_lidar_up RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

set(DIESEL_DRIVER_LIVOX_NEEDS_SDK_AT_LINK 0)
if(DIESEL_BUILD_DRIVER_LIVOX)
    get_target_property(_diesel_livox_library_type diesel_platform_driver_livox TYPE)
    if(_diesel_livox_library_type STREQUAL "STATIC_LIBRARY")
        set(DIESEL_DRIVER_LIVOX_NEEDS_SDK_AT_LINK 1)
    endif()
endif()

install(FILES package.xml DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME})
install(TARGETS diesel_platform_driver_livox
    EXPORT diesel_platform_driver_livoxTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

install(EXPORT diesel_platform_driver_livoxTargets
    FILE diesel_platform_driver_livoxTargets.cmake
    NAMESPACE diesel_platform::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/diesel_platform_driver_livox
)

install(FILES cmake/FindLivoxSDK2.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/diesel_platform_driver_livox)

configure_package_config_file(
    cmake/diesel_platform_driver_livoxConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/diesel_platform_driver_livoxConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/diesel_platform_driver_livox
)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/diesel_platform_driver_livoxConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/diesel_platform_driver_livoxConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/diesel_platform_driver_livoxConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/diesel_platform_driver_livox
)
