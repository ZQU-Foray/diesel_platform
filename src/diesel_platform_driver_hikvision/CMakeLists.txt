cmake_minimum_required(VERSION 3.16)
project(diesel_platform_driver_hikvision VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

option(DIESEL_BUILD_DRIVER_HIKVISION "Build the driver against Hikvision MVS" OFF)
option(DIESEL_PLATFORM_BUILD_TESTS "Build driver unit tests" ON)
option(DIESEL_HIKVISION_BUILD_TOOLS "Build Hikvision diagnostic tools (requires driver SDK ON)" OFF)
# 原生 USB3 Vision 后端：直接走 U3V 协议（libusb），不需要 MVS SDK。
# AUTO = 找到 libusb 就开；显式 OFF 可在没有 libusb 的机器上只测协议/语义层。
set(DIESEL_HIKVISION_NATIVE_USB3 "AUTO" CACHE STRING
    "Build the native USB3 Vision backend (libusb, no MVS SDK): ON/OFF/AUTO")
set_property(CACHE DIESEL_HIKVISION_NATIVE_USB3 PROPERTY STRINGS AUTO ON OFF)

if(DIESEL_BUILD_DRIVER_HIKVISION)
    set(DIESEL_DRIVER_HIKVISION_HAS_SDK_VALUE 1)
else()
    set(DIESEL_DRIVER_HIKVISION_HAS_SDK_VALUE 0)
endif()

set(DIESEL_MVS_PROVIDER "SYSTEM" CACHE STRING
    "MVS provider: SYSTEM (system paths/CMAKE_PREFIX_PATH, e.g. /opt/MVS) or PREBUILT (DIESEL_MVS_ROOT)")
set_property(CACHE DIESEL_MVS_PROVIDER PROPERTY STRINGS SYSTEM PREBUILT)

find_package(diesel_platform_core REQUIRED)
find_package(Threads REQUIRED)

# manifest ZIP 解压用 zlib 的 raw inflate（windowBits=-15）：USB3 Vision 规范规定
# manifest 是 ZIP，且必须支持 deflate；自己实现 inflate 不值得。
find_package(ZLIB REQUIRED)
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
    pkg_check_modules(LIBUSB IMPORTED_TARGET libusb-1.0)
endif()

if(DIESEL_HIKVISION_NATIVE_USB3 STREQUAL "AUTO")
    if(TARGET PkgConfig::LIBUSB)
        set(DIESEL_HIKVISION_NATIVE_USB3 ON)
    else()
        set(DIESEL_HIKVISION_NATIVE_USB3 OFF)
        message(STATUS
            "未找到 libusb-1.0（pkg-config libusb-1.0）；原生 USB3 Vision 后端关闭。"
            "安装 libusb-1.0-0-dev 后重新 configure 即可自动开启。")
    endif()
endif()
if(DIESEL_HIKVISION_NATIVE_USB3 AND NOT TARGET PkgConfig::LIBUSB)
    message(FATAL_ERROR
        "DIESEL_HIKVISION_NATIVE_USB3=ON 需要 libusb-1.0（pkg-config libusb-1.0），"
        "请安装 libusb-1.0-0-dev 或改用 -DDIESEL_HIKVISION_NATIVE_USB3=OFF")
endif()

set(DIESEL_HIKVISION_CORE_SOURCES
    src/hikvision/camera.cpp
    src/hikvision/camera_bootstrap.cpp
    src/hikvision/camera_factory.cpp
    src/hikvision/mvs_nodes.cpp
    src/hikvision/timestamp.cpp
    src/hikvision/usb3_permissions.cpp
    # U3V 语义层：只依赖 RegisterIo 抽象与 zlib，不碰 libusb，可离线单测。
    src/hikvision/u3v/abrm.cpp
    src/hikvision/u3v/features.cpp
    src/hikvision/u3v/manifest.cpp
    src/hikvision/u3v/nodes.cpp
    src/hikvision/u3v/protocol.cpp
    # 取流协议层（SIRM 协商 + UVSP 解析 + 帧组装）：只依赖 RegisterIo/StreamEndpoint
    # 抽象，不碰 libusb，因此 OFF 构建与无相机单测都能编。
    src/hikvision/u3v/stream.cpp
    src/hikvision/u3v/xml.cpp
    src/hikvision/u3v/zip.cpp
)

set(DIESEL_HIKVISION_BACKEND_SOURCES
    src/hikvision/camera_public_factory.cpp
)

if(DIESEL_BUILD_DRIVER_HIKVISION)
    if(NOT DIESEL_MVS_PROVIDER STREQUAL "SYSTEM"
       AND NOT DIESEL_MVS_PROVIDER STREQUAL "PREBUILT")
        message(FATAL_ERROR
            "DIESEL_MVS_PROVIDER 只能是 SYSTEM 或 PREBUILT，"
            "当前为 ${DIESEL_MVS_PROVIDER}")
    endif()

    if(DIESEL_MVS_PROVIDER STREQUAL "PREBUILT" AND NOT DIESEL_MVS_ROOT)
        message(FATAL_ERROR
            "DIESEL_MVS_PROVIDER=PREBUILT 时必须设置 DIESEL_MVS_ROOT。")
    endif()

    list(PREPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
    find_package(MVS REQUIRED)

    get_target_property(_diesel_mvs_include MVS::MvCameraControl
        INTERFACE_INCLUDE_DIRECTORIES)
    get_target_property(_diesel_mvs_library MVS::MvCameraControl
        IMPORTED_LOCATION)

    if(DIESEL_MVS_PROVIDER STREQUAL "PREBUILT")
        # 避免误用系统里的另一份 SDK：头文件与库都必须位于指定前缀下。
        get_filename_component(_diesel_mvs_root "${DIESEL_MVS_ROOT}" REALPATH)
        get_filename_component(_diesel_mvs_include_real "${_diesel_mvs_include}" REALPATH)
        get_filename_component(_diesel_mvs_library_real "${_diesel_mvs_library}" REALPATH)
        string(FIND "${_diesel_mvs_include_real}" "${_diesel_mvs_root}/" _include_position)
        string(FIND "${_diesel_mvs_library_real}" "${_diesel_mvs_root}/" _library_position)
        if(NOT _include_position EQUAL 0 OR NOT _library_position EQUAL 0)
            message(FATAL_ERROR
                "PREBUILT 模式要求 SDK 位于 DIESEL_MVS_ROOT=${DIESEL_MVS_ROOT} 之下，"
                "实际 include=${_diesel_mvs_include}，library=${_diesel_mvs_library}")
        endif()
    endif()

    list(APPEND DIESEL_HIKVISION_BACKEND_SOURCES src/hikvision/mvs_api_real.cpp)
    message(STATUS "MVS (${DIESEL_MVS_PROVIDER}): ${_diesel_mvs_library}")
    message(STATUS "MVS include: ${_diesel_mvs_include}")
else()
    list(APPEND DIESEL_HIKVISION_BACKEND_SOURCES src/hikvision/mvs_api_stub.cpp)
    message(STATUS "MVS 未启用；驱动使用 stub（open 返回 kSdkUnavailable）")
endif()

if(DIESEL_HIKVISION_NATIVE_USB3)
    # 原生后端：libusb 传输层 + U3V 门面 + MvsApi 适配器。它们与 MVS 后端可共存，
    # 由 camera_public_factory 按相机传输类型分派。
    list(APPEND DIESEL_HIKVISION_BACKEND_SOURCES
        src/hikvision/native_mvs_api.cpp
        src/hikvision/u3v/control.cpp
        src/hikvision/u3v/transport.cpp
    )
    message(STATUS "原生 USB3 Vision 后端已启用（libusb ${LIBUSB_VERSION}）")
endif()

# 核心对象：不引用 make_mvs_api()，因此 mock 测试可在任何开关下不链接 SDK。
add_library(diesel_hikvision_core_objects OBJECT ${DIESEL_HIKVISION_CORE_SOURCES})
target_include_directories(diesel_hikvision_core_objects
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(diesel_hikvision_core_objects PUBLIC diesel_platform::adapted
                                                    diesel_platform::net
                                            PRIVATE ZLIB::ZLIB)

# 后端对象：真实 SDK 或 stub，二选一。
add_library(diesel_hikvision_backend_objects OBJECT ${DIESEL_HIKVISION_BACKEND_SOURCES})
target_include_directories(diesel_hikvision_backend_objects
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(diesel_hikvision_backend_objects PUBLIC diesel_platform::adapted)
# camera_public_factory.cpp 在 backend_objects 内编译，必须自己看到这个开关；
# 主库上的同名公开定义只传播给链接方（camera_up 等），两者不重复。
if(DIESEL_HIKVISION_NATIVE_USB3)
    target_compile_definitions(diesel_hikvision_backend_objects
        PRIVATE DIESEL_HIKVISION_HAS_NATIVE_USB3=1)
else()
    target_compile_definitions(diesel_hikvision_backend_objects
        PRIVATE DIESEL_HIKVISION_HAS_NATIVE_USB3=0)
endif()
# udev 规则的安装目录在配置期确定，供错误提示里的“规则在哪”指向真实安装位置
# （colcon 前缀不是 /usr/local，硬编码会让提示指错）。见 native_mvs_api.cpp。
target_compile_definitions(diesel_hikvision_backend_objects PRIVATE
    DIESEL_USB3_UDEV_RULE_DIR="${CMAKE_INSTALL_FULL_DATADIR}/diesel/udev")

if(DIESEL_BUILD_DRIVER_HIKVISION)
    target_link_libraries(diesel_hikvision_backend_objects PRIVATE MVS::MvCameraControl)
endif()
if(DIESEL_HIKVISION_NATIVE_USB3)
    target_link_libraries(diesel_hikvision_backend_objects PRIVATE PkgConfig::LIBUSB)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(diesel_hikvision_core_objects PRIVATE -Wall -Wextra -Wpedantic)
    target_compile_options(diesel_hikvision_backend_objects PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_library(diesel_platform_driver_hikvision
    $<TARGET_OBJECTS:diesel_hikvision_core_objects>
    $<TARGET_OBJECTS:diesel_hikvision_backend_objects>
)
add_library(diesel_platform::driver_hikvision ALIAS diesel_platform_driver_hikvision)

set_target_properties(diesel_platform_driver_hikvision PROPERTIES
    EXPORT_NAME driver_hikvision
    INSTALL_RPATH_USE_LINK_PATH FALSE
)

target_include_directories(diesel_platform_driver_hikvision
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(diesel_platform_driver_hikvision
    PUBLIC diesel_platform::adapted diesel_platform::net
    PRIVATE Threads::Threads ZLIB::ZLIB
)
if(DIESEL_BUILD_DRIVER_HIKVISION)
    target_link_libraries(diesel_platform_driver_hikvision PRIVATE MVS::MvCameraControl)
endif()
if(DIESEL_HIKVISION_NATIVE_USB3)
    target_link_libraries(diesel_platform_driver_hikvision PRIVATE PkgConfig::LIBUSB)
endif()

# 描述“已安装产物”的能力：1=真实 SDK 后端，0=stub。
target_compile_definitions(diesel_platform_driver_hikvision
    PUBLIC DIESEL_DRIVER_HIKVISION_HAS_SDK=${DIESEL_DRIVER_HIKVISION_HAS_SDK_VALUE})

if(DIESEL_HIKVISION_NATIVE_USB3)
    set(DIESEL_HIKVISION_NATIVE_USB3_VALUE 1)
else()
    set(DIESEL_HIKVISION_NATIVE_USB3_VALUE 0)
endif()
# 原生 USB3 Vision 后端是否编进产物：驱动内部与上层工具据此分派/提示。
target_compile_definitions(diesel_platform_driver_hikvision
    PUBLIC DIESEL_HIKVISION_HAS_NATIVE_USB3=${DIESEL_HIKVISION_NATIVE_USB3_VALUE})

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(diesel_platform_driver_hikvision PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(DIESEL_PLATFORM_BUILD_TESTS)
    enable_testing()
    find_package(GTest REQUIRED)

    # 生命周期/配置映射/时间换算：只链 core 对象 + mock，永远不依赖 SDK。
    add_executable(diesel_platform_driver_hikvision_tests
        test/hikvision/camera_test.cpp
        test/hikvision/camera_bootstrap_test.cpp
        test/hikvision/config_mapping_test.cpp
        test/hikvision/timestamp_test.cpp
        test/hikvision/mvs_error_test.cpp
    )
    target_include_directories(diesel_platform_driver_hikvision_tests
        PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(diesel_platform_driver_hikvision_tests
        PRIVATE
            diesel_hikvision_core_objects
            diesel_platform::adapted
            diesel_platform::net
            GTest::gtest_main
            Threads::Threads)

    # 后端能力测试：OFF 断言 kSdkUnavailable，ON 只验证构造，不打开设备。
    add_executable(diesel_platform_driver_hikvision_backend_tests
        test/hikvision/backend_test.cpp
    )
    target_include_directories(diesel_platform_driver_hikvision_backend_tests
        PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(diesel_platform_driver_hikvision_backend_tests
        PRIVATE
            diesel_platform_driver_hikvision
            GTest::gtest_main
            Threads::Threads)

    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(diesel_platform_driver_hikvision_tests
            PRIVATE -Wall -Wextra -Wpedantic)
        target_compile_options(diesel_platform_driver_hikvision_backend_tests
            PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    # U3V 语义层：协议/ABRM/manifest/XML/节点与权限提示，全部不接相机、不链 libusb。
    add_executable(diesel_platform_driver_hikvision_u3v_tests
        test/hikvision/u3v_protocol_test.cpp
        test/hikvision/u3v_abrm_test.cpp
        test/hikvision/u3v_manifest_test.cpp
        test/hikvision/u3v_zip_test.cpp
        test/hikvision/u3v_xml_test.cpp
        test/hikvision/u3v_features_test.cpp
        test/hikvision/u3v_nodes_test.cpp
        test/hikvision/usb3_permissions_test.cpp
    )
    target_include_directories(diesel_platform_driver_hikvision_u3v_tests
        PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(diesel_platform_driver_hikvision_u3v_tests
        PRIVATE
            diesel_hikvision_core_objects
            diesel_platform::adapted
            diesel_platform::net
            GTest::gtest_main
            Threads::Threads
            ZLIB::ZLIB)

    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(diesel_platform_driver_hikvision_u3v_tests
            PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    include(GoogleTest)
    gtest_discover_tests(diesel_platform_driver_hikvision_u3v_tests)

    # 原生后端（libusb 事务 + MvsApi 适配）：只在启用原生后端时构建。
    if(DIESEL_HIKVISION_NATIVE_USB3)
        add_executable(diesel_platform_driver_hikvision_native_tests
            test/hikvision/u3v_transport_test.cpp
            test/hikvision/native_backend_test.cpp
            test/hikvision/u3v_stream_test.cpp
        )
        target_include_directories(diesel_platform_driver_hikvision_native_tests
            PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
        target_link_libraries(diesel_platform_driver_hikvision_native_tests
            PRIVATE
                diesel_platform_driver_hikvision
                GTest::gtest_main
                Threads::Threads
                PkgConfig::LIBUSB)
        if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(diesel_platform_driver_hikvision_native_tests
                PRIVATE -Wall -Wextra -Wpedantic)
        endif()
        gtest_discover_tests(diesel_platform_driver_hikvision_native_tests)
    endif()

    include(GoogleTest)
    gtest_discover_tests(diesel_platform_driver_hikvision_tests)
    gtest_discover_tests(diesel_platform_driver_hikvision_backend_tests)
endif()

if(DIESEL_HIKVISION_BUILD_TOOLS)
    # 原生 USB3 后端不依赖 MVS：没有 MVS 时允许只构建工具，
    # 这样 `camera_up --transport usb3` 能在未安装 MVS SDK 的机器上验证控制通道。
    if(NOT DIESEL_BUILD_DRIVER_HIKVISION AND NOT DIESEL_HIKVISION_NATIVE_USB3)
        message(FATAL_ERROR
            "DIESEL_HIKVISION_BUILD_TOOLS=ON 需要 DIESEL_BUILD_DRIVER_HIKVISION=ON "
            "或 DIESEL_HIKVISION_NATIVE_USB3=ON")
    endif()

    add_executable(diesel_hikvision_dump apps/camera_dump.cpp apps/viewer.cpp)
    target_link_libraries(diesel_hikvision_dump PRIVATE diesel_platform_driver_hikvision)

    # --view 的实时预览依赖 SDL2，但它是可选的：找不到就只少了这个功能，
    # 工具其余部分照常可用（viewer.cpp 里走 DIESEL_HIKVISION_HAVE_SDL2=0 的退化实现）。
    find_package(SDL2 QUIET)
    if(TARGET SDL2::SDL2)
        target_link_libraries(diesel_hikvision_dump PRIVATE SDL2::SDL2)
    elseif(SDL2_FOUND AND SDL2_INCLUDE_DIRS AND SDL2_LIBRARIES)
        # 部分发行版只提供变量，不给 IMPORTED target。
        target_include_directories(diesel_hikvision_dump PRIVATE ${SDL2_INCLUDE_DIRS})
        target_link_libraries(diesel_hikvision_dump PRIVATE ${SDL2_LIBRARIES})
    endif()

    if(TARGET SDL2::SDL2 OR (SDL2_FOUND AND SDL2_LIBRARIES))
        set(DIESEL_HIKVISION_HAVE_SDL2 1)
        message(STATUS "SDL2 已找到：diesel_hikvision_dump 支持 --view 实时预览")
    else()
        set(DIESEL_HIKVISION_HAVE_SDL2 0)
        message(STATUS "SDL2 未找到：diesel_hikvision_dump 不带 --view 实时预览")
    endif()
    target_compile_definitions(diesel_hikvision_dump
        PRIVATE DIESEL_HIKVISION_HAVE_SDL2=${DIESEL_HIKVISION_HAVE_SDL2})

    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(diesel_hikvision_dump PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    install(TARGETS diesel_hikvision_dump RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

    # 一键自举：网络编排（可经 pkexec）+ 相机启动 + 取帧健康确认，与 diesel_lidar_up 对齐。
    add_executable(diesel_hikvision_up apps/camera_up.cpp)
    target_include_directories(diesel_hikvision_up
        PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    # 安装后的 helper 不在 PATH 里，编译期给一个默认绝对路径；路径由 core 包
    # 导出（DIESEL_PLATFORM_NET_HELPER），这里不重复拼目录名。
    target_compile_definitions(diesel_hikvision_up PRIVATE
        DIESEL_NET_HELPER_DEFAULT="${DIESEL_PLATFORM_NET_HELPER}")
    target_link_libraries(diesel_hikvision_up
        PRIVATE diesel_platform_driver_hikvision diesel_platform::net)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(diesel_hikvision_up PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    install(TARGETS diesel_hikvision_up RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

set(DIESEL_DRIVER_HIKVISION_NEEDS_SDK_AT_LINK 0)
if(DIESEL_BUILD_DRIVER_HIKVISION)
    get_target_property(_diesel_hikvision_library_type
        diesel_platform_driver_hikvision TYPE)
    if(_diesel_hikvision_library_type STREQUAL "STATIC_LIBRARY")
        set(DIESEL_DRIVER_HIKVISION_NEEDS_SDK_AT_LINK 1)
    endif()
endif()

install(FILES package.xml DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME})

# udev 规则：与 MVS 共存（MODE/GROUP 只放宽到 plugdev 可读写），装在 share 下由
# 部署方 sudo install 到 /etc/udev/rules.d/，不直接写系统目录（#19）。
install(DIRECTORY data/udev/
    DESTINATION ${CMAKE_INSTALL_DATADIR}/diesel/udev
    FILES_MATCHING PATTERN "*.rules")
install(TARGETS diesel_platform_driver_hikvision
    EXPORT diesel_platform_driver_hikvisionTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

install(EXPORT diesel_platform_driver_hikvisionTargets
    FILE diesel_platform_driver_hikvisionTargets.cmake
    NAMESPACE diesel_platform::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/diesel_platform_driver_hikvision
)

install(FILES cmake/FindMVS.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/diesel_platform_driver_hikvision)

configure_package_config_file(
    cmake/diesel_platform_driver_hikvisionConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/diesel_platform_driver_hikvisionConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/diesel_platform_driver_hikvision
)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/diesel_platform_driver_hikvisionConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/diesel_platform_driver_hikvisionConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/diesel_platform_driver_hikvisionConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/diesel_platform_driver_hikvision
)
