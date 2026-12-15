#ifndef __MODCRITICAL_SECTION_CONF_H
#define __MODCRITICAL_SECTION_CONF_H

#include "libXHU_RRC_LIB_Conf.h"

#if (!(libUSE_FREERTOS))
/* 芯片设备总头文件由使用方根据实际芯片指定, 例如:
 *   #define XHU_RRC_LIB_DEVICE_HEADER "stm32f4xx.h"
 * 或通过 CMake 传入 -DXHU_RRC_LIB_DEVICE_HEADER=stm32f4xx.h
 */
#ifndef XHU_RRC_LIB_DEVICE_HEADER
  #error "未定义 XHU_RRC_LIB_DEVICE_HEADER: 请将其定义为所用芯片的设备总头文件 (例如 \"stm32f4xx.h\")."
#endif
#include XHU_RRC_LIB_DEVICE_HEADER
#define configCRITICAL_NEST_DEPTH_MAX           16
#endif

#endif
