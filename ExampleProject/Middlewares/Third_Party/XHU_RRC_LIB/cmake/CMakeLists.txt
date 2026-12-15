cmake_minimum_required(VERSION 3.16)

project(XHU_RRC_LIB C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

# 相对于本文件的上层目录 (项目根目录)
get_filename_component(XHU_RRC_LIB_ROOT "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)

# 库源文件
set(XHU_RRC_LIB_SOURCES
    ${XHU_RRC_LIB_ROOT}/Src/Critical_Section.c
    ${XHU_RRC_LIB_ROOT}/Src/DJI_Motor.c
    ${XHU_RRC_LIB_ROOT}/Src/HEAP.c
    ${XHU_RRC_LIB_ROOT}/Src/PID.c
)

# 库头文件
set(XHU_RRC_LIB_HEADERS
    ${XHU_RRC_LIB_ROOT}/Inc/HEAP.h
    ${XHU_RRC_LIB_ROOT}/Inc/XHU_RRC_LIB_HEAP_Def.h
    ${XHU_RRC_LIB_ROOT}/Inc/XHU_RRC_LIB.h
    ${XHU_RRC_LIB_ROOT}/Inc/DJI_Motor.h
    ${XHU_RRC_LIB_ROOT}/Inc/Critical_Section.h
    ${XHU_RRC_LIB_ROOT}/Inc/xhu_rrc_lib_core.h
    ${XHU_RRC_LIB_ROOT}/Inc/XHU_RRC_LIB_DJI_Motor_Def.h
    ${XHU_RRC_LIB_ROOT}/Inc/PID.h
    ${XHU_RRC_LIB_ROOT}/Inc/Motor.h
    ${XHU_RRC_LIB_ROOT}/Conf/libXHU_RRC_LIB_Conf.h
    ${XHU_RRC_LIB_ROOT}/Conf/mod_Critical_Section_Conf.h
    ${XHU_RRC_LIB_ROOT}/Conf/mod_HEAP_Conf.h
    ${XHU_RRC_LIB_ROOT}/Conf/mod_Motor_Conf.h
    ${XHU_RRC_LIB_ROOT}/Conf/mod_PID_Conf.h
)

add_library(XHU_RRC_LIB STATIC ${XHU_RRC_LIB_SOURCES} ${XHU_RRC_LIB_HEADERS})

# PID.c 使用了 math.h 中的数学函数 (如 roundf), 静态库本身不包含实现, 链接时需在库之后追加 -lm
target_link_libraries(XHU_RRC_LIB PUBLIC m)

# 头文件目录, 传递给链接本库的目标
target_include_directories(XHU_RRC_LIB PUBLIC
    ${XHU_RRC_LIB_ROOT}/Inc
    ${XHU_RRC_LIB_ROOT}/Conf
)

# 部分源文件依赖芯片设备总头文件 (具体型号由使用方决定), 由使用方通过该变量传入
set(XHU_RRC_LIB_DEPEND_ON_CMSIS_INCLUDE_DIR "" CACHE PATH "包含芯片设备总头文件的目录")
if(NOT XHU_RRC_LIB_DEPEND_ON_CMSIS_INCLUDE_DIR)
    message(FATAL_ERROR
        "未指定 CMSIS 头文件目录! 请通过 -DXHU_RRC_LIB_DEPEND_ON_CMSIS_INCLUDE_DIR=<路径> 指定包含芯片设备总头文件的目录.")
endif()
if(NOT IS_DIRECTORY "${XHU_RRC_LIB_DEPEND_ON_CMSIS_INCLUDE_DIR}")
    message(FATAL_ERROR
        "XHU_RRC_LIB_DEPEND_ON_CMSIS_INCLUDE_DIR 指定的路径不存在或不是目录: ${XHU_RRC_LIB_DEPEND_ON_CMSIS_INCLUDE_DIR}")
endif()

# 芯片设备总头文件名 (由使用方按实际芯片指定, 如 stm32f4xx.h / stm32f1xx.h 等)
set(XHU_RRC_LIB_DEVICE_HEADER "" CACHE STRING "芯片设备总头文件名, 例如 stm32f4xx.h")
if(NOT XHU_RRC_LIB_DEVICE_HEADER)
    message(FATAL_ERROR
        "未指定芯片设备总头文件! 请通过 -DXHU_RRC_LIB_DEVICE_HEADER=<文件名> 指定 (例如 stm32f4xx.h).")
endif()
if(NOT EXISTS "${XHU_RRC_LIB_DEPEND_ON_CMSIS_INCLUDE_DIR}/${XHU_RRC_LIB_DEVICE_HEADER}")
    message(FATAL_ERROR
        "在 ${XHU_RRC_LIB_DEPEND_ON_CMSIS_INCLUDE_DIR} 中未找到 ${XHU_RRC_LIB_DEVICE_HEADER}, 请检查 CMSIS 头文件目录或设备头文件名是否正确.")
endif()

target_include_directories(XHU_RRC_LIB PRIVATE ${XHU_RRC_LIB_DEPEND_ON_CMSIS_INCLUDE_DIR})
target_compile_definitions(XHU_RRC_LIB PRIVATE
    XHU_RRC_LIB_DEVICE_HEADER="${XHU_RRC_LIB_DEVICE_HEADER}"
)

# 使用 XHU_RRC_LIB 需要定义 XHU_RRC_LIB_ENABLE
target_compile_definitions(XHU_RRC_LIB PUBLIC XHU_RRC_LIB_ENABLE)

# 安装规则
include(GNUInstallDirs)
install(TARGETS XHU_RRC_LIB
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(FILES ${XHU_RRC_LIB_HEADERS}
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/XHU_RRC_LIB
)
