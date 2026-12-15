#ifndef __MOTOR_H
#define __MOTOR_H

#include "stdint.h"

#undef  ESC_ID_1
#undef  ESC_ID_2
#undef  ESC_ID_3
#undef  ESC_ID_4
#undef  ESC_ID_5
#undef  ESC_ID_6
#undef  ESC_ID_7
#undef  ESC_ID_8

#define ESC_ID_1              1
#define ESC_ID_2              2
#define ESC_ID_3              3
#define ESC_ID_4              4
#define ESC_ID_5              5
#define ESC_ID_6              6
#define ESC_ID_7              7
#define ESC_ID_8              8

typedef int ESC_ID;

typedef enum    //  如果有更多CAN总线可以自行添加.
{
  can_bus_1 = 0,
  can_bus_2 = 1
} can_bus;

/**
  *@brief 用于存放电机情况的过程变量(实际值).
  */
typedef struct
{
	float Angle;        /*!<  输出轴转过的角度.              */
	float Omega;        /*!<  输出轴的角速度.                */
  float Omega_ecd;    /*!<  输出轴的角速度,由编码器测得.   */
  float Torque;       /*!<  输出轴的扭矩.                  */
  float Current;      /*!<  实际的电流.                    */
  float Temperate;    /*!<  实际的温度.                    */
} PV_t;

#endif
