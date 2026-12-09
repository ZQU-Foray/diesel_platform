cmake_minimum_required(VERSION 3.16)
project(diesel_platform_core VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

option(DIESEL_PLATFORM_BUILD_TESTS "Build diesel_platform unit tests" ON)
# 免密 polkit 规则默认不安装：安装后 `diesel` 组在本地活跃会话里可直接提权配置
# 网桥，属于放宽权限的部署选择，必须由部署方显式打开（B6-3）。
option(DIESEL_INSTALL_POLKIT_RULE
    "Install the passwordless polkit rule for the diesel group (widens privileges)" OFF)

find_package(yaml-cpp REQUIRED)

add_library(diesel_platform_core
    src/time/clock.cpp
    src/result/error.cpp
    src/param/value.cpp
    src/param/result.cpp
    src/param/yaml_utils.cpp
    src/param/validation.cpp
    src/param/schema.cpp
    src/param/snapshot.cpp
    src/param/store.cpp
    src/param/source.cpp
    src/param/yaml_source.cpp
    src/param/manager.cpp
    src/config/resolver.cpp
    src/config/exporter.cpp
    src/config/tool.cpp
)
add_library(diesel_platform::core ALIAS diesel_platform_core)

# 安装后的导入名保持 diesel_platform::core（命名空间不随包名变化）。
set_target_properties(diesel_platform_core PROPERTIES EXPORT_NAME core)

add_library(diesel_platform_adapted
    src/adapted/config_binder.cpp
    src/adapted/livox_packet_error.cpp
    src/adapted/mvs_error.cpp
)
add_library(diesel_platform::adapted ALIAS diesel_platform_adapted)
set_target_properties(diesel_platform_adapted PROPERTIES EXPORT_NAME adapted)
target_include_directories(diesel_platform_adapted
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(diesel_platform_adapted PUBLIC diesel_platform_core)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(diesel_platform_adapted PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_library(diesel_platform_net
    src/net/probe.cpp
    src/net/process.cpp
    src/net/nm_backend.cpp
    src/net/polkit.cpp
    src/net/netlink_backend.cpp
    src/net/netlink_wire.cpp
    src/net/setup.cpp
    src/net/bootstrap.cpp
)
add_library(diesel_platform::net ALIAS diesel_platform_net)
set_target_properties(diesel_platform_net PROPERTIES EXPORT_NAME net)
target_include_directories(diesel_platform_net
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(diesel_platform_net PUBLIC diesel_platform_core)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(diesel_platform_net PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_library(diesel_platform_link
    src/link/usb_cdc_port.cpp
    src/link/robolink_crc.cpp
    src/link/robolink_frame.cpp
    src/link/robolink_frame_parser.cpp
    src/link/robolink_codec.cpp
    src/link/robolink_byte_channel.cpp
    src/link/robolink_host_link.cpp
)
add_library(diesel_platform::link ALIAS diesel_platform_link)
set_target_properties(diesel_platform_link PROPERTIES EXPORT_NAME link)
target_include_directories(diesel_platform_link
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(diesel_platform_link PUBLIC diesel_platform_core)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(diesel_platform_link PRIVATE -Wall -Wextra -Wpedantic)
endif()

target_include_directories(diesel_platform_core
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)

# yaml-cpp 的名字跨版本不一致：本机 0.7 只导出裸名 `yaml-cpp`，新版本给
# `yaml-cpp::yaml-cpp`。两个坑都实测过：裸名写进导出文件会让下游退化成
# `-lyaml-cpp` 库名搜索；用 ALIAS 补命名空间名又会被导出器改回裸名。
# 因此：构建树用 INTERFACE IMPORTED 补出命名空间名（导出器不会改写它），
# 链接接口直接写 `yaml-cpp::yaml-cpp`，导出文件与下游保持同一个名字；
# 下游的补名在 diesel_platform_coreConfig.cmake.in 里做同样的事。
if(NOT TARGET yaml-cpp::yaml-cpp)
    add_library(yaml-cpp::yaml-cpp INTERFACE IMPORTED)
    set_target_properties(yaml-cpp::yaml-cpp PROPERTIES
        INTERFACE_LINK_LIBRARIES yaml-cpp)
endif()
target_link_libraries(diesel_platform_core PUBLIC yaml-cpp::yaml-cpp)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(diesel_platform_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(DIESEL_PLATFORM_BUILD_TESTS)
    enable_testing()
    find_package(GTest REQUIRED)

    add_executable(diesel_platform_tests
        test/time/clock_test.cpp
        test/result/result_test.cpp
        test/container/spsc_queue_test.cpp
        test/param/value_test.cpp
        test/param/schema_test.cpp
        test/param/store_test.cpp
        test/param/yaml_source_test.cpp
        test/param/manager_test.cpp
        test/config/resolver_test.cpp
        test/config/exporter_test.cpp
        test/adapted/types_test.cpp
        test/adapted/frame_pool_test.cpp
        test/adapted/config_binder_test.cpp
        test/adapted/fake_sensor_test.cpp
        test/adapted/mvs_error_test.cpp
        test/adapted/livox_packet_error_test.cpp
        test/adapted/time_info_test.cpp
        test/net/net_types_test.cpp
        test/net/probe_test.cpp
        test/net/netlink_wire_test.cpp
        test/net/polkit_test.cpp
        test/net/process_test.cpp
        test/net/rollback_test.cpp
        test/net/setup_test.cpp
        test/net/nm_backend_test.cpp
        test/net/bootstrap_test.cpp
        test/link/usb_cdc_port_test.cpp
        test/link/robolink_crc_test.cpp
        test/link/robolink_frame_test.cpp
        test/link/robolink_frame_parser_test.cpp
        test/link/robolink_codec_test.cpp
        test/link/robolink_byte_channel_test.cpp
        test/link/robolink_host_link_test.cpp
        test/link/robolink_golden_vector_test.cpp
        test/link/robolink_validation_matrix_test.cpp
    )
    # RoboLink v0.2 黄金向量：拷贝自 foray_mcu/test/data/robolink/golden_v0_2.txt，
    # 来源与 sha256 见 test/link/data/README.md。
    target_compile_definitions(diesel_platform_tests PRIVATE
        DIESEL_ROBOLINK_GOLDEN_FILE="${CMAKE_CURRENT_SOURCE_DIR}/test/link/data/golden_v0_2.txt")
    # 测试公共工具按 `#include "support/xxx.hpp"` 引用，根为测试源码目录。
    target_include_directories(diesel_platform_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
    target_link_libraries(diesel_platform_tests
        PRIVATE diesel_platform_link diesel_platform_net diesel_platform_adapted
                diesel_platform_core GTest::gtest_main
    )
    # 网络层的内部实现（netlink_wire.hpp 的收包校验）允许被单测直接链接，
    # 以便在没有真实网卡/特权的情况下覆盖 seq/pid/超时逻辑。
    target_include_directories(diesel_platform_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    # 测试公共工具按 `#include "support/xxx.hpp"` 引用，根为测试源码目录。
    target_include_directories(diesel_platform_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)

    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(diesel_platform_tests PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    include(GoogleTest)
    gtest_discover_tests(diesel_platform_tests)
endif()

install(FILES package.xml DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME})

# 特权网络 helper：只能由 pkexec/polkit 以 root 启动，安装到 libexec 避免被
# 普通用户直接调用；实际参数白名单在工具内校验。
#
# 目录只在这里定义一次：驱动侧（diesel_lidar_up / diesel_hikvision_up）不拼路径，
# 而是用 find_package(diesel_platform_core) 得到的 DIESEL_PLATFORM_NET_HELPER
# （见 cmake/diesel_platform_coreConfig.cmake.in）作为编译期默认值。
set(DIESEL_HELPER_PATH_REL
    "${CMAKE_INSTALL_LIBEXECDIR}/${PROJECT_NAME}/diesel-net-helper")
# 构建期给当前前缀下的绝对路径；安装后的包由 Config 在下游前缀下重新解析。
set(DIESEL_PLATFORM_NET_HELPER "${CMAKE_INSTALL_PREFIX}/${DIESEL_HELPER_PATH_REL}")
add_executable(diesel-net-helper apps/diesel_net_helper.cpp)
target_link_libraries(diesel-net-helper PRIVATE diesel_platform_net)
# 授权判定函数是 net 库的内部实现（src/net/polkit.hpp），helper 直接复用同一份。
target_include_directories(diesel-net-helper PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(diesel-net-helper PRIVATE -Wall -Wextra -Wpedantic)
endif()
install(TARGETS diesel-net-helper RUNTIME DESTINATION ${CMAKE_INSTALL_LIBEXECDIR}/${PROJECT_NAME})

# polkit：把 helper 注册成 org.diesel.netconfig.bootstrap，pkexec 只放行该程序。
set(DIESEL_HELPER_PATH "${DIESEL_PLATFORM_NET_HELPER}")
configure_file(data/polkit/org.diesel.netconfig.policy.in
    ${CMAKE_CURRENT_BINARY_DIR}/org.diesel.netconfig.policy
    @ONLY)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/org.diesel.netconfig.policy
    DESTINATION ${CMAKE_INSTALL_DATADIR}/polkit-1/actions)
# 可选免密规则：装到 rules.d 后 diesel 组在本机活跃会话里不再弹授权。
# 默认不装；不装时 pkexec 按 policy 的 auth_admin_keep 弹一次授权（权限更紧）。
if(DIESEL_INSTALL_POLKIT_RULE)
    install(FILES data/polkit/60-diesel-netconfig.rules
        DESTINATION ${CMAKE_INSTALL_DATADIR}/polkit-1/rules.d)
else()
    message(STATUS
        "diesel_platform: 未安装 polkit 免密规则（-DDIESEL_INSTALL_POLKIT_RULE=ON 可启用）")
endif()

install(TARGETS diesel_platform_core diesel_platform_adapted diesel_platform_net diesel_platform_link
    EXPORT diesel_platform_coreTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

install(EXPORT diesel_platform_coreTargets
    FILE diesel_platform_coreTargets.cmake
    NAMESPACE diesel_platform::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/diesel_platform_core
)

# ${CMAKE_INSTALL_PREFIX} 不会随 configure_package_config_file 的 @PACKAGE_INIT@
# 重定位；用 PATH_VARS 把 helper 路径换算成 PACKAGE_PREFIX_DIR 派生值，下游用
# --prefix / CPack 换前缀时导出的路径跟着变。
configure_package_config_file(
    cmake/diesel_platform_coreConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/diesel_platform_coreConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/diesel_platform_core
    PATH_VARS DIESEL_PLATFORM_NET_HELPER
)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/diesel_platform_coreConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/diesel_platform_coreConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/diesel_platform_coreConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/diesel_platform_core
)
