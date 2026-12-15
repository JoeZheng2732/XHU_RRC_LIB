# Install script for directory: /home/joe-zheng/project/mcu/stm32/XHU_RRC_LIB/cmake

# Set the install prefix
if(NOT DEFINED CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX "/usr/local")
endif()
string(REGEX REPLACE "/$" "" CMAKE_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")

# Set the install configuration name.
if(NOT DEFINED CMAKE_INSTALL_CONFIG_NAME)
  if(BUILD_TYPE)
    string(REGEX REPLACE "^[^A-Za-z0-9_]+" ""
           CMAKE_INSTALL_CONFIG_NAME "${BUILD_TYPE}")
  else()
    set(CMAKE_INSTALL_CONFIG_NAME "Debug")
  endif()
  message(STATUS "Install configuration: \"${CMAKE_INSTALL_CONFIG_NAME}\"")
endif()

# Set the component getting installed.
if(NOT CMAKE_INSTALL_COMPONENT)
  if(COMPONENT)
    message(STATUS "Install component: \"${COMPONENT}\"")
    set(CMAKE_INSTALL_COMPONENT "${COMPONENT}")
  else()
    set(CMAKE_INSTALL_COMPONENT)
  endif()
endif()

# Install shared libraries without execute permission?
if(NOT DEFINED CMAKE_INSTALL_SO_NO_EXE)
  set(CMAKE_INSTALL_SO_NO_EXE "1")
endif()

# Is this installation the result of a crosscompile?
if(NOT DEFINED CMAKE_CROSSCOMPILING)
  set(CMAKE_CROSSCOMPILING "FALSE")
endif()

# Set default install directory permissions.
if(NOT DEFINED CMAKE_OBJDUMP)
  set(CMAKE_OBJDUMP "/usr/bin/objdump")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib" TYPE STATIC_LIBRARY FILES "/home/joe-zheng/project/mcu/stm32/XHU_RRC_LIB/build/libXHU_RRC_LIB.a")
endif()

if(CMAKE_INSTALL_COMPONENT STREQUAL "Unspecified" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/include/XHU_RRC_LIB" TYPE FILE FILES
    "/home/joe-zheng/project/mcu/stm32/XHU_RRC_LIB/Inc/HEAP.h"
    "/home/joe-zheng/project/mcu/stm32/XHU_RRC_LIB/Inc/XHU_RRC_LIB_HEAP_Def.h"
    "/home/joe-zheng/project/mcu/stm32/XHU_RRC_LIB/Inc/XHU_RRC_LIB.h"
    "/home/joe-zheng/project/mcu/stm32/XHU_RRC_LIB/Inc/DJI_Motor.h"
    "/home/joe-zheng/project/mcu/stm32/XHU_RRC_LIB/Inc/Critical_Section.h"
    "/home/joe-zheng/project/mcu/stm32/XHU_RRC_LIB/Inc/xhu_rrc_lib_core.h"
    "/home/joe-zheng/project/mcu/stm32/XHU_RRC_LIB/Inc/XHU_RRC_LIB_DJI_Motor_Def.h"
    "/home/joe-zheng/project/mcu/stm32/XHU_RRC_LIB/Inc/PID.h"
    "/home/joe-zheng/project/mcu/stm32/XHU_RRC_LIB/Inc/Motor.h"
    "/home/joe-zheng/project/mcu/stm32/XHU_RRC_LIB/Conf/libXHU_RRC_LIB_Conf.h"
    "/home/joe-zheng/project/mcu/stm32/XHU_RRC_LIB/Conf/mod_Critical_Section_Conf.h"
    "/home/joe-zheng/project/mcu/stm32/XHU_RRC_LIB/Conf/mod_HEAP_Conf.h"
    "/home/joe-zheng/project/mcu/stm32/XHU_RRC_LIB/Conf/mod_Motor_Conf.h"
    "/home/joe-zheng/project/mcu/stm32/XHU_RRC_LIB/Conf/mod_PID_Conf.h"
    )
endif()

if(CMAKE_INSTALL_COMPONENT)
  set(CMAKE_INSTALL_MANIFEST "install_manifest_${CMAKE_INSTALL_COMPONENT}.txt")
else()
  set(CMAKE_INSTALL_MANIFEST "install_manifest.txt")
endif()

string(REPLACE ";" "\n" CMAKE_INSTALL_MANIFEST_CONTENT
       "${CMAKE_INSTALL_MANIFEST_FILES}")
file(WRITE "/home/joe-zheng/project/mcu/stm32/XHU_RRC_LIB/build/${CMAKE_INSTALL_MANIFEST}"
     "${CMAKE_INSTALL_MANIFEST_CONTENT}")
