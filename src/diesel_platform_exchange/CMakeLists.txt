cmake_minimum_required(VERSION 3.16)
project(diesel_platform_exchange VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

# ROS 通道是**可选 target**：默认 OFF，此时本包与 core 一样是纯 C++ 包，
# 不探测、不链接 rclcpp / sensor_msgs。
option(DIESEL_PLATFORM_WITH_ROS "Build the diesel_platform_exchange_ros target" OFF)
option(DIESEL_PLATFORM_BUILD_TESTS "Build diesel_platform exchange unit tests" ON)

find_package(diesel_platform_core REQUIRED)

# ---- exchange_ipc：进程内直通（恒存在） ----
#
# 静态库：Exchange 层把 Adapted 的返回值交给消费者，`ERROR` 分类的错误对象、
# 异常路径与编译期开关（-D_GLIBCXX_ASSERTIONS 等）必须与下游主程序一致，
# 静态链接能规避「库与主程序各带一份 libstdc++ 异常 ABI」的分裂问题。
add_library(diesel_platform_exchange_ipc STATIC
    src/binding.cpp
    src/ipc.cpp
)
add_library(diesel_platform::exchange_ipc ALIAS diesel_platform_exchange_ipc)
set_target_properties(diesel_platform_exchange_ipc PROPERTIES EXPORT_NAME exchange_ipc)
target_include_directories(diesel_platform_exchange_ipc
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(diesel_platform_exchange_ipc PUBLIC diesel_platform::adapted)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(diesel_platform_exchange_ipc PRIVATE -Wall -Wextra -Wpedantic)
endif()

set(DIESEL_EXCHANGE_EXPORT_TARGETS diesel_platform_exchange_ipc)
set(DIESEL_EXCHANGE_HAS_ROS 0)

# ---- exchange_ros：ROS 2 发布通道（仅 DIESEL_PLATFORM_WITH_ROS=ON） ----
if(DIESEL_PLATFORM_WITH_ROS)
    # ament_cmake 提供 ament_target_dependencies()：它按命名空间解析
    # rclcpp::rclcpp / sensor_msgs::sensor_msgs，导出文件里只会留下命名空间名，
    # 不会把裸库名 `rclcpp` 写进 diesel_platform_exchangeTargets.cmake（yaml-cpp 踩过）。
    find_package(ament_cmake REQUIRED)
    find_package(rclcpp REQUIRED)
    find_package(sensor_msgs REQUIRED)

    # binding.cpp 编进两个 target 而不是让 ros 依赖 ipc：下游只想要 ros 时不该
    # 被拉入 ipc，而两个通道又必须共用一张设备绑定表（见 src/binding.cpp 注释）。
    # 绑定表的份数由链接方式决定（实测）：
    # - 两个 STATIC 库同链进一个可执行文件：链接器对同一组符号去重 → 只有一张表；
    # - 两个 .so 各带一份 binding.o、按默认方式加载：注册表仍是同一个外部符号
    #   → 同样只有一张表（2026-12-10 以 SHARED 组合实测，跨通道共用表用例通过）；
    # - 只有对注册表做符号隔离（-Bsymbolic / --exclude-libs / hidden 可见性）才会
    #   分裂成两张表；这类组合本仓未构造、未实测。
    # 结论依赖链接器的符号解析行为，没有编译期保证；将来若某通道改为插件式加载
    # 并做了符号隔离，需重新评估，届时宜把绑定表提成单独的共享 target。
    add_library(diesel_platform_exchange_ros STATIC
        src/binding.cpp
        src/ros_source.cpp
    )
    add_library(diesel_platform::exchange_ros ALIAS diesel_platform_exchange_ros)
    set_target_properties(diesel_platform_exchange_ros PROPERTIES EXPORT_NAME exchange_ros)
    target_include_directories(diesel_platform_exchange_ros
        PUBLIC
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
            $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    )
    # ros 不依赖 ipc：绑定表见上方 binding.cpp 的注释。
    target_link_libraries(diesel_platform_exchange_ros PUBLIC diesel_platform::adapted)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(diesel_platform_exchange_ros PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    # public：ros.hpp 在公共头里引用 rclcpp/logger.hpp、sensor_msgs/msg/image.hpp，
    # 下游必须拿到同一套 include 路径与命名空间 target。
    ament_target_dependencies(diesel_platform_exchange_ros PUBLIC rclcpp sensor_msgs)

    list(APPEND DIESEL_EXCHANGE_EXPORT_TARGETS diesel_platform_exchange_ros)
    set(DIESEL_EXCHANGE_HAS_ROS 1)
else()
    message(STATUS "diesel_platform_exchange: 未构建 exchange_ros（-DDIESEL_PLATFORM_WITH_ROS=ON 可启用）")
endif()

if(DIESEL_PLATFORM_BUILD_TESTS)
    enable_testing()
    find_package(GTest REQUIRED)

    # 用例数按 target 计：每个可执行文件至少一个用例，`ctest -N` 能看见 N > 0。
    add_executable(diesel_platform_exchange_ipc_tests
        test/fake_device.hpp
        test/source_contract_test.cpp
        test/ipc_passthrough_test.cpp
        test/time_info_test.cpp
    )
    target_include_directories(diesel_platform_exchange_ipc_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
    target_link_libraries(diesel_platform_exchange_ipc_tests
        PRIVATE diesel_platform_exchange_ipc GTest::gtest_main
    )
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(diesel_platform_exchange_ipc_tests PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    include(GoogleTest)
    gtest_discover_tests(diesel_platform_exchange_ipc_tests)

    if(DIESEL_PLATFORM_WITH_ROS)
        add_executable(diesel_platform_exchange_ros_tests
            test/fake_device.hpp
            test/ros_time_test.cpp
        )
        target_include_directories(diesel_platform_exchange_ros_tests
            PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
        # 测试自身同时链接 ipc 与 ros：§8 的时间对照要拿 ipc lease 与 header.stamp
        # 比对。这只是测试可执行文件的依赖，两个库之间不互相依赖。
        target_link_libraries(diesel_platform_exchange_ros_tests
            PRIVATE diesel_platform_exchange_ros diesel_platform_exchange_ipc GTest::gtest_main
        )
        ament_target_dependencies(diesel_platform_exchange_ros_tests PUBLIC rclcpp sensor_msgs)
        if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(diesel_platform_exchange_ros_tests
                PRIVATE -Wall -Wextra -Wpedantic)
        endif()
        gtest_discover_tests(diesel_platform_exchange_ros_tests)
    endif()
endif()

install(FILES package.xml DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME})
install(TARGETS ${DIESEL_EXCHANGE_EXPORT_TARGETS}
    EXPORT diesel_platform_exchangeTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

install(EXPORT diesel_platform_exchangeTargets
    FILE diesel_platform_exchangeTargets.cmake
    NAMESPACE diesel_platform::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/diesel_platform_exchange
)

configure_package_config_file(
    cmake/diesel_platform_exchangeConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/diesel_platform_exchangeConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/diesel_platform_exchange
)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/diesel_platform_exchangeConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/diesel_platform_exchangeConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/diesel_platform_exchangeConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/diesel_platform_exchange
)
