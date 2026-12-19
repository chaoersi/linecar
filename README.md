# 巡线小车动作接口调用指南

适用于 STM32F407ZGT6、HAL 和当前 X 型麦轮解算。接口见 [motion.h](UserApp/motion.h)，实现见 [motion.c](UserApp/motion.c)，调用入口见 [main.c](Core/Src/main.c)。

**已接入 X42S 自由协议驱动，默认 CAR_MODE=0 禁用 CAN，尚未实车验证。** 配置集中在 [x42.h](UserApp/x42.h)，修改后重新编译烧录。仅适用于 X 固件、固定 6B 校验、开启命令接收应答（02）、关闭主动上报，不能直接用于 Emm 或 CANopen。参考 [X42S 手册](https://www.scribd.com/document/1077494978/) 第 4、5 章。

## 首次上车

1. 断电核对通信小板方向、线序、端接和供电。电机设 CAN1_MAP，默认 1 Mbps。程序直接管理 PD0/PD1 AF9、CAN1、FIFO0 和邮箱0，不要再让 CubeMX 初始化同一外设。仅支持 PCLK1 为 16 或 42 MHz，当前 HSI 16 MHz 的总线稳定性需实测，正式运行建议核实晶振后采用外部时钟。
2. 改 CAR_MODE 为 1，仅接一台，PROBE_ID 填实物地址。每 500 ms 查询一次 3A。car_ready=1 只表示 CAN 已初始化。观察 car_status[0]，-1 表示无有效回复，0x01 表示使能，0x02 位表示到位，0x04/08 位表示堵转或保护。逐台确认地址，查询成功不能证明固件类型。核对 X 固件后再试运动。
3. 四轮架空，按左前、右前、左后、右后填 WHEEL_IDS 和 WHEEL_SIGNS。直驱轮填 WHEEL_DIAMETER 和 TURN_RADIUS（均为毫米），后者取轴距与轮距之和的一半。先让四台驱动就绪，再以 CAR_MODE=2 复位主控。程序不自动使能。仅启动时尝试绑定一次，car_ready=2 表示绑定成功，0 时检查四台使能、堵转、通信及尺寸。
4. 先设 car_timeout（1～30000 ms），再设 car_arg，最后写 car_command。命令会被消费并清零。1 直行、2 横移、3 旋转（±360°以内），参数见下表。4 到路口，5 侧面见线，6 旋转找线，后两项参数负右、正左。-1 取消。首测可用 3000、30、1 前进 30 mm。观察 car_state。运行中正命令丢弃。不要在运动中打断点，调试器暂停时无法执行停车。保留物理断电手段并验证驱动失联保护。
5. CAN 请求在主循环短时轮询，单次等回包最多 6 ms，四轮累计会影响控制周期。指令确认后广播同步，停车先广播再逐台确认。异常后排查并复位驱动清除可能残留的同步命令。定距动作要求有位移的每轮先观察到未到位，再连续三轮查询全部到位；很短的位移可能超时。计数为 0.1°，直驱每圈 3600，非编码器原始值。

模拟测试见 [x42_test.c](tests/x42_test.c)，用主机 GCC 在工程根目录执行 `gcc -std=c11 -IUserApp -DCAR_MODE=2 -DWHEEL_DIAMETER=60 -DTURN_RADIUS=100 tests/x42_test.c UserApp/x42.c UserApp/motion.c -o x42_test.exe` 后运行生成的程序。模拟不覆盖物理总线或芯片寄存器。

## 1. 先记住三个调用规则

1. 在使用接口的 C 文件中加入 `#include "motion.h"`。保留 CMake 选项 `LINE_SENSOR_TEST=ON`，当前工程用它同时编译巡线和动作模块。
2. 每个动作只启动一次。返回 `MOTION_RUNNING` 表示已接受。动作不会排队，运行中提交下一条会被拒绝。
3. 主循环先采样，再调用一次 `Motion_Update(HAL_GetTick())`。收到 `MOTION_DONE` 才进入下一步。不要用长延时或空循环等待，否则采样和超时检查都会停下来。

## 2. 动作速查

以下每行都是独立示例。最后一个参数是超时上限，单位毫秒，必须大于零。5000 表示最多等 5 秒，实际到位可提前结束。

| 目的 | 调用示例 | 结束条件 |
|---|---|---|
| 前进 500 mm | `Motion_Drive(500, 5000)` | 四轮到位，负数后退 |
| 左移 300 mm | `Motion_Strafe(300, 5000)` | 四轮到位，负数右移 |
| 原地右转 90° | `Motion_Turn(-90, 3000)` | 四轮到位，正数左转 |
| 左右两侧分别走指定计数 | `Motion_MoveCounts(1000, 2000, 5000)` | 左前和左后各走 1000，右前和右后各走 2000 |
| 向前巡线到下一个路口 | `Motion_ToCross(5000)` | 车头检测到新的宽白线 |
| 向前巡线到左侧见线 | `Motion_ToSideLine(SIDE_LEFT, 5000)` | 左侧任一探头见白线，右侧用 `SIDE_RIGHT` |
| 向右旋转找线 | `Motion_TurnToLine(SIDE_RIGHT, 3000)` | 车头中间两个探头中至少一个重新见线，左转用 `SIDE_LEFT` |
| 立即取消当前动作 | `Motion_Stop()` | 请求停车，下一次更新检查是否回到 `MOTION_IDLE` |

**定距直行不自动纠偏。** 前四个接口只使用电机相对位置反馈。按角度旋转依据轮子行程估算，未使用陀螺仪。需要沿白线走时使用 `Motion_ToCross` 或 `Motion_ToSideLine`。这里把“水平转”按原地转向处理，把“码”按左右两侧相对计数处理。

## 3. 一条完整路线怎么写

示例路线为前进 500 mm、原地左转 90°、沿线到下一个路口停车。假设转完后车头已对准白线。以下代码供接入驱动后使用，默认等待手动启动。

把下面的变量和函数放进 `main.c` 的 `USER CODE BEGIN 0` 区域，保留原有头文件和初始化。请保持 `LINE_SENSOR_TEST` 开启。

```c
static volatile int start_request;   // 确认场地和硬件就绪后，由按键等置 1
static volatile MotionState route_result = MOTION_IDLE;
static unsigned step;                // 0 等待，1 直行，2 转向，3 巡线

static void Route_Update(MotionState state)
{
    if (step == 0) {
        if (!start_request) return;
        start_request = 0;
        if (state != MOTION_IDLE && state != MOTION_DONE) {
            route_result = state;
            return;
        }
        route_result = Motion_Drive(500, 5000);
        step = 1;
    } else {
        start_request = 0;           // 忽略运动期间的重复启动
        if (state == MOTION_RUNNING) return;
        if (state != MOTION_DONE || step == 3) {
            route_result = state;    // 取消、故障、超时或全程结束
            step = 0;
            return;
        }
        if (step == 1) {
            route_result = Motion_Turn(90, 3000);
            step = 2;
        } else {
            route_result = Motion_ToCross(5000);
            step = 3;
        }
    }
    if (route_result != MOTION_RUNNING) step = 0;
}
```

若改用自动路线，在主循环保留 `line_sensor_poll(now);`，仅在模式 2 且绑定成功时将 `Car_Update();` **替换**为下面这行。此时不再处理 car_command，另行提供取消按键。

```c
Route_Update(Motion_Update(HAL_GetTick()));
```

主循环应是唯一的动作调用者。需要中途取消时，在主循环清除 `start_request` 并调用 `Motion_Stop()`，让路线收到空闲或故障状态。不要在中断里直接调用动作函数。

| 返回值 | 调用方怎么处理 |
|---|---|
| `MOTION_IDLE` | 空闲或主动取消，等待启动 |
| `MOTION_RUNNING` | 继续轮询，不重复提交 |
| `MOTION_DONE` | 已满足结束条件，停车回调返回成功，可提交下一步 |
| `MOTION_REJECTED` | 本次请求未接受。检查驱动绑定、忙状态、方向、超时和位移是否换算为零。已有动作仍可能在运行 |
| `MOTION_TIMEOUT` | 动作超过时限，已请求停车。检查阻挡、到位反馈和找线条件 |
| `MOTION_FAULT` | 检查电机通信、停车回调、传感器数据和丢线情况 |

超时或故障后先确认车已停稳并排除原因，再手动调用 `Motion_Stop()`。只有下一次更新返回 `MOTION_IDLE` 才重新启动。通信中断时软件无法保证停车指令送达，首测架空车轮并保留可直接切断电机电源的手段。

## 4. 电机驱动如何接入

当前 [x42.c](UserApp/x42.c) 中的 Car_Init 已负责初始化和绑定，[car_can.c](UserApp/car_can.c) 负责帧收发。以下只供更换驱动参考，无需重复绑定。

驱动组需要提供一个 [MotionPort](UserApp/motion.h) 结构体。下面的回调名和标定常量是待实现的占位符，不能直接编译。

```c
MotionPort port = {
    .tick = HAL_GetTick,
    .move = Motor_MoveFour,
    .speed = Motor_SpeedFour,
    .feedback = Motor_Feedback,
    .stop = Motor_StopAll,
    .counts_per_mm = COUNTS_PER_MM,
    .turn_radius_mm = TURN_RADIUS_MM,
    .strafe_factor = STRAFE_FACTOR
};
int bound = Motion_Bind(&port);  // 仅当 bound == 1 才允许启动
```

| 字段 | 驱动实现要求 |
|---|---|
| `tick` | 返回毫秒时间，与 `Motion_Update` 使用同一时钟 |
| `move(Wheels)` | 接收四轮相对计数，清掉上一条到位标志，按驱动限制设置速度与加速度 |
| `speed(Wheels)` | 接收四轮有符号 RPM，随新传感器帧更新 |
| `feedback()` | 失联或故障返回 -1，正常运行返回 0，仅本次位置指令四轮均到位时返回 1 |
| `stop()` | 停止全部电机，成功返回 1。move 和 speed 也按成功 1、失败 0 返回 |
| `counts_per_mm` | 车轮每转对应的指令计数 ÷ 车轮周长 mm。核对指令单位、减速比和编码器单位 |
| `turn_radius_mm` | 初值取（前后轴距 + 左右轮距）÷ 2，按实测转角修正 |
| `strafe_factor` | 初值可取 1，之后用旧系数 × 目标距离 ÷ 实测距离校正 |

三个标定参数必须为正。四轮顺序是 `fl, fr, rl, rr`（左前、右前、左后、右后），正值统一表示车轮向前滚动。驱动层负责映射实际 CAN 地址和安装正反向。不能直接把 PCB 插座号当作电机地址。

## 5. 联调与排查

默认 LF1 在车头、LF2 在左、LF3 在右。先在调试器观察 `lf[0]`、`lf[1]`、`lf[2]`。沿线动作启动前，所需模块必须已有有效样本。

| 现象 | 优先检查 |
|---|---|
| 车不动 | 查看启动返回值、绑定结果和 `heartbeat`。使用路线示例时检查 `start_request` |
| 一开始就故障 | 车头及所选侧面模块的 `status` 应为 `LF_OK`，样本年龄不能超过 60 ms |
| 纠偏方向反了 | 查看 `line.white_mask`，最高位对应车左，白线为 1。居中示例为 `0x18`。核对 [line_sensor.c](UserApp/line_sensor.c) 中的 `white_low`、`left_bit7` |
| 路口不停或误停 | [line_decode.h](UserApp/line_decode.h) 暂将连续至少 5 个白点判为宽线。宽线仅是路口候选，需按场地标定 |
| 刚启动就压在线上却不停 | 三种找线动作都要求先连续 2 个新样本不满足目标，再连续 3 个新样本满足目标。重复读同一帧不会累计 |
| 前进巡线中途停止 | 前进巡线只接受单条线或宽线，丢线或分叉会触发故障。旋转找线允许短暂看不到线 |

电脑模拟测试见 [tests/motion_test.c](tests/motion_test.c)。在工程根目录、已配置本机 GCC 的 PowerShell 中运行以下命令。测试只使用模拟回调，不连接电机。

```powershell
gcc -std=c11 -Wall -Wextra -IUserApp tests/motion_test.c UserApp/motion.c -o motion_test.exe
if ($LASTEXITCODE -eq 0) { .\motion_test.exe }
```

预期输出为 `motion tests PASS`。模拟通过后仍需逐轮验证方向、停车、反馈和实车距离。
