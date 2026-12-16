# XHU_RRC_LIB

XHU_RRC_LIB 是 XHU_RRC 实验室使用的 STM32 嵌入式软件库，包含以下模块：

| 模块 | 头文件 | 说明 |
|---|---|---|
| 临界区保护 | `Critical_Section.h` | 关中断/恢复中断的嵌套临界区保护，也可切换为 FreeRTOS 临界区 |
| 内存管理 | `HEAP.h` | 基于 FreeRTOS heap_4 的 `MALLOC` / `FREE`，不依赖 FreeRTOS 也可独立使用 |
| PID 控制器 | `PID.h` | 位置式 PID，支持前馈、积分衰减、微分一阶滤波、参数读写、动态/静态创建实例 |
| DJI 电机 | `DJI_Motor.h` | GM6020 / M3508 / M2006 电机对象管理与 CAN 反馈解析 |

库内部通过 `Conf/` 下的头文件进行配置，通过 CMake 构建为静态库 `libXHU_RRC_LIB.a`。

---

## 目录结构

```
XHU_RRC_LIB/
├── cmake/
│   └── CMakeLists.txt      # 静态库构建脚本
├── Conf/                   # 模块配置文件 (需要按项目修改)
│   ├── libXHU_RRC_LIB_Conf.h
│   ├── mod_Critical_Section_Conf.h
│   ├── mod_HEAP_Conf.h
│   ├── mod_Motor_Conf.h
│   └── mod_PID_Conf.h
├── Inc/                    # 对外头文件
│   ├── XHU_RRC_LIB.h       # 总入口头文件
│   ├── Critical_Section.h
│   ├── HEAP.h
│   ├── PID.h
│   ├── DJI_Motor.h
│   ├── Motor.h
│   └── ...
└── Src/                    # 源文件
    ├── Critical_Section.c
    ├── HEAP.c
    ├── PID.c
    └── DJI_Motor.c
```

---

## 配置说明

使用前请根据项目情况检查 `Conf/` 下的配置。

### `Conf/libXHU_RRC_LIB_Conf.h`

```c
#define libUSE_FREERTOS   DISABLE_lib_   // 是否使用 FreeRTOS
#define libUSE_DJIMOTOR   ENABLE_lib_    // 是否编译 DJI 电机模块
```

### `Conf/mod_Critical_Section_Conf.h`

- 在 `libUSE_FREERTOS` 为 `DISABLE` 时，通过 `XHU_RRC_LIB_DEVICE_HEADER` 宏包含芯片设备总头文件（如 `"stm32f4xx.h"`），使用 CMake 构建时由 `XHU_RRC_LIB_DEVICE_HEADER` 变量自动传入，无需手工修改。
- `configCRITICAL_NEST_DEPTH_MAX`：临界区最大嵌套层数，默认 16。
- 注意：`stm32f4xx.h` 等设备头文件还会检查具体芯片型号宏（例如 `STM32F427xx`）并包含 `core_cm4.h` 等 CMSIS Core 头文件。编译库源文件时必须同时提供这些配置，否则会出现
  `#error "Please select first the target STM32F4xx device used in your application"` 或 `__get_PRIMASK` / `__disable_irq` / `__set_PRIMASK` 隐式声明错误。具体做法见下文“在项目中使用”一节。

### `Conf/mod_HEAP_Conf.h`

```c
#define configTOTAL_HEAP_SIZE   10240   // 独立堆大小，单位: 字节
```

仅在未使用 FreeRTOS 时生效。使用 FreeRTOS 时 `MALLOC`/`FREE` 的底层实现由 FreeRTOS 提供。

### `Conf/mod_PID_Conf.h`

```c
#define PID_OUTPUT_F_IS_STRICT_ONLY_READ   1
#define PID_READ_DATA_RETRY_CONUT_MAX      5
```

- `PID_OUTPUT_F_IS_STRICT_ONLY_READ`：为 1 时只能通过 `PID_GetOutput_f` 读取 PID 输出，适合多任务场景；为 0 时可使用 `PID_GetPublic` 直接访问。

### `Conf/mod_Motor_Conf.h` 与 `Inc/XHU_RRC_LIB_DJI_Motor_Def.h`

`mod_Motor_Conf.h` 在 `libUSE_DJIMOTOR` 开启时会包含 `XHU_RRC_LIB_DJI_Motor_Def.h`，其中定义了电机注册表容量：

```c
#define _DJIMOTOR_USE_CAN_BUS_NUMBER_             2   // 支持的 CAN 总线数量
#define _DJIMOTOR_MAX_NUMBER_PER_BUS_             8   // 每条总线最大电机数量
```

如需增加 CAN 总线或电机数量，同时修改 `Inc/Motor.h` 中的 `can_bus` 枚举 / `ESC_ID_*` 宏定义。

### `Conf/mod_Critical_Section_Conf.h` 的芯片头文件配置

在 CMake 配置阶段，必须传入：

- `XHU_RRC_LIB_DEPEND_ON_CMSIS_INCLUDE_DIR`：包含芯片设备总头文件的目录
- `XHU_RRC_LIB_DEVICE_HEADER`：设备总头文件名，如 `stm32f4xx.h`、`stm32f1xx.h`

CMake 会校验目录存在且目录下存在该头文件，否则配置阶段直接报错。

---

## 构建与安装

### 环境要求

- CMake >= 3.16
- C11 交叉编译工具链（STM32 工程使用 `arm-none-eabi-gcc`）

### 本地/交叉编译

独立构建静态库时，除了两个 CMake 路径变量外，编译器还需要芯片型号宏和 CMSIS Core 头文件路径。准备工具链文件（示例 `arm-none-eabi.cmake`）：

```cmake
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_CXX_COMPILER arm-none-eabi-g++)

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# -DSTM32F427xx: 芯片型号宏 (按实际芯片替换)
# -I.../CMSIS/Include: CMSIS Core 头文件目录 (core_cm4.h 等)
set(CMAKE_C_FLAGS_INIT
    "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DSTM32F427xx -I/path/to/CMSIS/Include")
```

然后配置并构建：

```bash
cmake -S cmake -B build \
      -DCMAKE_TOOLCHAIN_FILE=/path/to/arm-none-eabi.cmake \
      -DCMAKE_BUILD_TYPE=Release \
      -DXHU_RRC_LIB_DEPEND_ON_CMSIS_INCLUDE_DIR=/path/to/Drivers/CMSIS/Device/ST/STM32F4xx/Include \
      -DXHU_RRC_LIB_DEVICE_HEADER=stm32f4xx.h
cmake --build build
```

注意：

- `-mcpu`、`-mthumb`、`-mfloat-abi` 等编译选项必须与最终固件工程保持一致。
- 芯片型号宏必须与最终固件工程保持一致，否则设备头文件会报错或选择错误的芯片定义。
- `stm32f4xx.h` 等设备总头文件通常还会包含 `core_cmX.h`（如 `core_cm4.h`），因此即使只通过 `XHU_RRC_LIB_DEPEND_ON_CMSIS_INCLUDE_DIR` 指定了设备头文件目录，仍需提供 CMSIS Core 的 include 路径。

构建产物：`build/libXHU_RRC_LIB.a`。

### 安装到指定前缀

```bash
cmake --install build --prefix /path/to/install
```

安装后的目录结构：

```
/path/to/install/
├── lib/
│   └── libXHU_RRC_LIB.a
└── include/
    └── XHU_RRC_LIB/
        ├── XHU_RRC_LIB.h
        ├── PID.h
        ├── HEAP.h
        ├── ...
        └── mod_HEAP_Conf.h
```

如果使用 Keil / IAR 等 IDE，可直接将 `libXHU_RRC_LIB.a` 添加到工程，并把上述 `include/XHU_RRC_LIB` 目录加入头文件搜索路径。

---

## 在项目中使用

使用本库必须定义宏 `XHU_RRC_LIB_ENABLE`，然后包含总头文件：

```c
#define XHU_RRC_LIB_ENABLE
#include "XHU_RRC_LIB.h"
```

在 CMake 工程中通过链接目标方式使用时，该宏和 `Inc/`、`Conf/` 头文件路径会自动传递，无需手动定义。

### 方式一：CMake 子目录集成（推荐）

将本库作为子目录或 git submodule 放到主工程中。STM32CubeMX 生成的 CMake 工程中，`stm32cubemx` 接口目标已经提供了芯片型号宏（如 `STM32F427xx`）以及 CMSIS Core / HAL 头文件路径，可直接链接给库目标：

```cmake
# 必须在 add_subdirectory 之前设置
set(XHU_RRC_LIB_DEPEND_ON_CMSIS_INCLUDE_DIR
    "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Device/ST/STM32F4xx/Include"
    CACHE PATH "" FORCE)
set(XHU_RRC_LIB_DEVICE_HEADER "stm32f4xx.h"
    CACHE STRING "" FORCE)

add_subdirectory(cmake/stm32cubemx)
add_subdirectory(Middlewares/Third_Party/XHU_RRC_LIB/cmake)

# 为 XHU_RRC_LIB 提供芯片型号宏与 CMSIS Core 头文件路径
# (ExampleProject 中使用 CubeMX 生成的 stm32cubemx 接口目标)
target_link_libraries(XHU_RRC_LIB PRIVATE stm32cubemx)

target_link_libraries(${PROJECT_NAME} PRIVATE stm32cubemx XHU_RRC_LIB)
```

如果主工程不是 CubeMX 生成的 CMake 工程（没有 `stm32cubemx` 目标），则手动为库目标补充芯片型号宏和 CMSIS Core 头文件路径，例如：

```cmake
target_include_directories(XHU_RRC_LIB PRIVATE
    "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Include")
target_compile_definitions(XHU_RRC_LIB PRIVATE STM32F427xx)
```

其中 `STM32F427xx` 需按实际芯片替换，并与主工程编译时使用的型号宏保持一致。

> 注意：`add_subdirectory` 的两个路径不能合并成一条写给 `cmake/stm32cubemx`，否则第二个路径会被当作 `stm32cubemx` 的 binary directory，`XHU_RRC_LIB` 目标不会被加入工程。
>
> `PID.c` 使用了 `math.h` 中的函数（如 `roundf`），库的 CMake 目标已通过 `target_link_libraries(XHU_RRC_LIB PUBLIC m)` 声明依赖，最终链接时 `-lm` 会自动排在 `libXHU_RRC_LIB.a` 之后，无需手工处理。

主工程源码中正常 `#include "XHU_RRC_LIB.h"` 即可。

### 方式二：手动链接已安装的静态库

不使用 CMake 时，将 `libXHU_RRC_LIB.a` 和头文件加入工程：

- 头文件路径：`.../include/XHU_RRC_LIB`
- 预处理宏：`XHU_RRC_LIB_ENABLE`
- 链接：`libXHU_RRC_LIB.a`（放在调用它的目标之后）
- 数学库：`-lm` 必须放在 `libXHU_RRC_LIB.a` 之后，否则会报 `roundf` 等符号未定义
- 若开启 `libUSE_FREERTOS`，还需提供 FreeRTOS 头文件路径并链接 FreeRTOS 堆实现

### FreeRTOS 模式

将 `Conf/libXHU_RRC_LIB_Conf.h` 中的 `libUSE_FREERTOS` 改为 `ENABLE_lib_`：

- `Critical_Section.c` 使用 `taskENTER_CRITICAL()` / `taskEXIT_CRITICAL()`，需要 `FreeRTOS.h`、`task.h` 及 FreeRTOS 实现
- `HEAP.h` 会包含 `FreeRTOS.h`，`MALLOC`/`FREE` 依赖 FreeRTOS 堆实现（例如 `heap_4.c` 提供的 `pvPortMalloc` / `vPortFree`）

> 注意：库的源文件和主工程必须使用同一份 `Conf/` 配置头，否则结构体布局或函数实现可能不一致。修改配置时请直接修改 `Conf/` 中的头文件，而不是通过 `-D` 覆盖。

---

## 模块使用示例

### 内存管理 HEAP

```c
#include "XHU_RRC_LIB.h"

int *buf = (int *)MALLOC(16 * sizeof(int));
if (buf != NULL) {
    buf[0] = 1;
    /* 使用 buf ... */
}

FREE(buf);  // 释放内存并将 buf 置为 NULL
```

其它接口：`GetFreeHeapSize()`、`GetMinimumEverFreeHeapSize()`、`GetHeapStats()`、`Free_Only()`。

### PID 控制器

```c
#include "XHU_RRC_LIB.h"

PID_t pid = New_PID_Instance();

PID_Basic_Param_t param = {
    .Kp = 1.0f, .Ki = 0.1f, .Kd = 0.01f, .Kf = 0.0f,
    .Alpha = 0.8f,       // 微分一阶滤波系数, 范围 (0, 1)
    .Epsilon = 0.01f,    // 误差死区
    .Summax = 100.0f,    // 积分限幅
    .Outputmax = 1000.0f,// 输出限幅
    .SumOp_region = 50.0f // 积分有效区间
};
PID_SetBasicParam(pid, &param);
PID_Enable_All(pid);     // 或单独 PID_Enable_P/I/D/F

float output;
PID_Status st = PID_Control(set_point, measure, pid, NULL);
if (st == PID_OK) {
    PID_GetOutput_f(pid, &output);
}

Delete_PID_Instance(pid);
```

也可通过 `PID_SetParam_Kp()` 等接口单独设置参数，`PID_ResetContainer()` 清空积分等中间变量。采样周期可通过 `PID_SetParam_dt()` 设置（默认 1.0）。不使用动态内存时，可以用 `PID_Sizeof_Instance()` 获取实例所需字节数，准备一块满足对齐要求的静态缓冲区，调用 `PID_Instance_MemInit(mem)` 初始化后将其强制转换为 `PID_t` 使用；静态实例不应调用 `Delete_PID_Instance`（该宏会释放内存）。

### 临界区保护

```c
#include "XHU_RRC_LIB.h"

Critical_Enter();
/* 需要保护的共享数据操作 */
Critical_Exit();
```

### DJI 电机

电机对象的构造函数为：

```c
Motor_t New_GM6020_Instance(ESC_ID ESC_ID_x_OR_Index, can_bus can_bus_x,
                            uint16_t samp_freq_hz, _Bool isESC_ID);
Motor_t New_M2006_Instance(ESC_ID ESC_ID_x_OR_Index, can_bus can_bus_x,
                           uint16_t samp_freq_hz, _Bool isESC_ID);
Motor_t New_M3508_Instance(ESC_ID ESC_ID_x_OR_Index, can_bus can_bus_x,
                           uint16_t samp_freq_hz, _Bool isESC_ID);
```

`ESC_ID_1` ~ `ESC_ID_8` 的宏值分别为 1 ~ 8，内部使用 0 ~ 7 作为注册表索引。`isESC_ID` 为真（1）时，第一个参数按 `ESC_ID_x` 宏传入，函数内部会减 1 转换为索引；为假（0）时，第一个参数直接作为 0 ~ 7 的索引使用，不再减 1。`djiMotor_CANFeedbackCallback` 使用相同的 ID 规则。

例如 `New_M3508_Instance(ESC_ID_1, can_bus_1, 1000, 1)` 与 `New_M3508_Instance(0, can_bus_1, 1000, 0)` 指向同一台 1 号电机。

```c
#include "XHU_RRC_LIB.h"

static void on_flag(Motor_t motor)
{
    PV_t pv;
    djiMotor_GetPV(motor, &pv);
    /* 使用 pv.Angle / pv.Omega / pv.Current / pv.Torque / pv.Temperate ... */
}

void motor_init(void)
{
    Motor_t m3508 = New_M3508_Instance(ESC_ID_1, can_bus_1, 1000, 1);
    if (m3508 == NULL) {
        return;
    }

    djiMotor_Set_MotorFlagCallback(0x0001, on_flag);
    djiMotor_Set_Flag(m3508, 0x0001);
}

/* CAN 接收中断/回调中解析电调反馈报文 */
void can_rx_callback(uint8_t *data)
{
    /* 按 ESC_ID 宏传入, isESC_ID 传 1 */
    djiMotor_CANFeedbackCallback(ESC_ID_1, can_bus_1, data, 1);

    /* 或直接传 0 ~ 7 的索引, isESC_ID 传 0 */
    // djiMotor_CANFeedbackCallback(0, can_bus_1, data, 0);
}

/* 周期性调用, 触发电机事件回调 */
void motor_update(Motor_t m3508)
{
    djiMotor_Flag_Callback(m3508);
}
```

`djiMotor_Set_MotorFlagCallback` 支持 `0x0001` ~ `0x8000` 共 16 个标志位。电机对象通过 `New_GM6020_Instance()` / `New_M3508_Instance()` / `New_M2006_Instance()` 创建，使用 `Delete_djiMotor_Instance()` 释放。`djiMotor_Back2Zero()` 可将编码器圈数和角度清零，`djiMotor_Set_ecd()` 等接口用于设置初始状态。

---

## 常见问题

1. **编译时报找不到 `stm32xxxx.h`**：检查 `XHU_RRC_LIB_DEPEND_ON_CMSIS_INCLUDE_DIR` 是否指向设备头文件所在目录，`XHU_RRC_LIB_DEVICE_HEADER` 是否与文件名一致；若设备头还依赖 `core_cmX.h`，补充 CMSIS Core include 路径。
2. **编译设备头时报 `Please select first the target STM32F4xx device`**：库目标缺少芯片型号宏（如 `STM32F427xx`）。在 CubeMX 工程中将 `stm32cubemx` 接口目标链接给 `XHU_RRC_LIB`，或手动 `target_compile_definitions(XHU_RRC_LIB PRIVATE STM32F427xx)`。
3. **编译 `Critical_Section.c` 时报 `__get_PRIMASK` / `__disable_irq` 隐式声明**：缺少 CMSIS Core 头文件路径，为库目标补充 `Drivers/CMSIS/Include`。
4. **链接时报 `roundf` 等数学函数未定义**：`-lm` 必须位于 `libXHU_RRC_LIB.a` 之后。使用 CMake 目标链接时已自动处理；手动链接时请把 `-lm` 放在库之后。
5. **包含 `XHU_RRC_LIB.h` 后什么也没有**：没有定义 `XHU_RRC_LIB_ENABLE`。
6. **静态库符号缺失**：检查是否定义了 `libUSE_DJIMOTOR` / `libUSE_FREERTOS` 配置，并确认链接顺序中静态库位于调用者之后。

## 使用案例

可参考同一仓库中的 `ExampleProject` 工程，其中 `CMakeLists.txt` 展示了将本库集成到 STM32CubeMX CMake 工程的方式，`Src/main.c` 展示了 PID 与 DJI 电机接口的基本用法。
