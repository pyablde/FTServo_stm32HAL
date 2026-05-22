# FTServo 六路舵机机械手 — 项目介绍文档

## 1. 项目概述

基于 **野火 STM32F103 指南者** 开发板 + **飞特 SCSCL** 串行舵机 ×6 构成的机械手控制系统。通过 K1/K2 两个按键切换状态机，USART2 半双工总线控制 6 个舵机，ILI9341 LCD 屏实时显示运行状态。

| 项 | 说明 |
|----|------|
| MCU | STM32F103VET6 (Cortex-M3, 512KB Flash, 64KB SRAM) |
| 开发板 | 野火指南者 |
| 舵机 | 飞特 SCSCL 串行总线舵机 ×6 |
| LCD | ILI9341 3.2寸电阻屏, 320×240, FSMC 8080并口 |
| 编译环境 | Keil MDK V5 (ARMCC V5.06) |
| HAL 版本 | STM32F1xx HAL Driver |

---

## 2. 硬件连接

### 2.1 引脚分配

| 功能 | 外设 | 引脚 | 参数 |
|------|------|------|------|
| 舵机总线 | USART2 | PA2(TX) / PA3(RX) | 1M bps, 半双工 |
| 调试输出 | USART1 | PA9(TX) / PA10(RX) | 115200 bps |
| 按键 K1 | GPIO | PA0 | 按下=高电平 |
| 按键 K2 | GPIO | PC13 | 按下=高电平 |
| LCD FSMC | GPIOD + GPIOE | D0~D15 + RD/WR/CS/DC | 8080 并口, 16bit |
| LCD 背光 | GPIO | PD12 | 低电平点亮 |
| LCD 复位 | GPIO | PE1 | |

### 2.2 舵机 ID 与关节

| ID | 关节 | 伸直位置 | 抓取位置 | 方向特性 | 状态 |
|----|------|---------|---------|---------|------|
| 1 | 大拇指旋转 | 800 | 300 | 值↓=弯曲 | 正常 |
| 2 | 大拇指弯曲 | 800 | 650 | 值↓=弯曲 | 正常 |
| 3 | 食指弯曲 | 512 | 224 | — | **已损坏** |
| 4 | 中指弯曲 | 700 | 950 | 值↑=弯曲 (反装) | 正常 |
| 5 | 无名指弯曲 | 850 | 610 | 值↓=弯曲 | 正常 |
| 6 | 小指弯曲 | 650 | 930 | 值↑=弯曲 (反装) | 正常 |

### 2.3 LCD FSMC 引脚详情

```
数据线 D0~D3   : PD14, PD15, PD0,  PD1
数据线 D4~D12  : PE7,  PE8,  PE9,  PE10, PE11, PE12, PE13, PE14, PE15
数据线 D13~D15 : PD8,  PD9,  PD10
控制线         : CS=PD7(NE1), RD=PD4(NOE), WR=PD5(NWE), DC=PD11(A16)
命令地址 0x60000000, 数据地址 0x60020000
```

---

## 3. 目录结构

```
FTServo_stm32HAL-main/
├── Core/
│   ├── Inc/
│   │   ├── main.h                  # HAL 主头文件
│   │   ├── stm32f1xx_hal_conf.h   # HAL 模块配置
│   │   ├── stm32f1xx_it.h         # 中断服务声明
│   │   ├── bsp_ili9341_lcd.h      # LCD 驱动头文件 (HAL 适配)
│   │   ├── fonts.h                # 英文字库头文件
│   │   └── lcd.h                  # LCD 显示界面 API
│   └── Src/
│       ├── main.c                 # ★ 主程序 (状态机/按键/舵机控制)
│       ├── stm32f1xx_it.c         # 中断服务函数
│       ├── stm32f1xx_hal_msp.c    # HAL 外设初始化
│       ├── bsp_ili9341_lcd.c      # LCD 驱动实现 (GPIO/FSMC/绘图)
│       ├── fonts.c                # 英文字模数据 (8x16/16x24/24x32)
│       └── lcd.c                  # LCD 显示界面实现 (状态/舵机/动画)
├── SCSLib/
│   ├── SCServo.h                  # 舵机库聚合头文件
│   ├── SCSCL.c + SCSCL.h          # 舵机应用层
│   ├── SCS.c + SCS.h              # 协议层
│   ├── SCSerail.c                 # 硬件抽象层 (缓冲写入)
│   └── INST.h                     # 协议指令码
├── Drivers/
│   ├── CMSIS/                     # Cortex-M3 内核支持
│   └── STM32F1xx_HAL_Driver/      # STM32F1 HAL 库
├── MDK-ARM/
│   └── stm32f1.uvprojx            # Keil MDK 工程文件
├── examples/
│   └── SCSCL/                     # 舵机库示例代码
└── stm32f1.ioc                    # STM32CubeMX 配置
```

---

## 4. 软件架构

### 4.1 分层结构

```
┌────────────────────────────────────────────────┐
│  main.c         用户应用层                       │
│  lcd.c          LCD 显示界面                    │
│  状态机 / 按键消抖 / 动画帧 / 分步抓取 / UI 刷新  │
├────────────────────────────────────────────────┤
│  SCServo.h      舵机库聚合头                     │
│  SCSCL.c        舵机应用层                       │
│  SCS.c          协议层 (包封装/校验)              │
│  SCSerail.c     硬件抽象层 (缓冲写入/发送)        │
├────────────────────────────────────────────────┤
│  bsp_ili9341_lcd.c  LCD 驱动层                  │
│  (FSMC 8080 写命令/数据, 点/线/矩形/圆/字符)     │
├────────────────────────────────────────────────┤
│  fonts.c         英文字库 (8x16 / 16x24 / 24x32) │
├────────────────────────────────────────────────┤
│  STM32F1xx HAL   硬件抽象层                     │
└────────────────────────────────────────────────┘
```

### 4.2 SyncWritePos 数据流 (同步广播写)

```
SyncWritePos(ID[], IDN, Position[], Time[], Speed[])
  │
  ├─ 循环打包: [Pos高,Pos低, Time高,Time低, Speed高,Speed低] ×6
  │   调用 Host2SCS() 做大小端转换 (setEnd(1) = 大端)
  │
  └─ syncWrite(ID=0xFE, IDN, MemAddr=42, buf, 6)
       │
       ├─ 包结构: [0xFF 0xFF] [0xFE] [Length] [INST_SYNC_WRITE=0x83]
       │          [MemAddr=42] [nLen=6] [ID1+6字节]...[ID6+6字节] [Checksum]
       │
       ├─ rFlushSCS()  →  ftBus_Delay()  →  HAL_Delay(1ms)
       ├─ writeSCS()   →  累积到 wBuf[128]
       └─ wFlushSCS()  →  ftUart_Send()  →  HAL_UART_Transmit(&huart2, ...)
```

### 4.3 LCD 显示更新流程

```
main loop
  │
  ├─ 状态/帧变化 → LCD_MarkDirty()    (设置脏标记)
  │
  └─ LCD_Update(state, pos, phase, frame)
       │
       ├─ 脏标记检查 (clean → 直接返回, 零开销)
       ├─ ILI9341_Clear()              (清屏)
       ├─ ILI9341_DispString_EN() × N  (绘制标题/状态/舵机表/提示)
       └─ 清除脏标记
```

---

## 5. 状态机

```
           K1按下                    K2按下
  ┌────── ──→ DEMO ←──────┐
  │ (演示动画)             │
  │    ↑                   │
  │  K1│再按               │K2 交叉
  │    ↓                   │
  │  IDLE ←──┐          ┌──┘
  │ (待机)   │          │
  │    ↑     │          │
  │  K2│再按 └── GRAB ──┘
  └────┘     K2按下 (抓取)
```

### 状态行为

| 状态 | 触发 | 舵机动作 | LCD 显示色 |
|------|------|---------|-----------|
| IDLE | 上电/按K1退出/按K2退出 | 全部伸直 | 白色 |
| DEMO | 按K1进入 | 双阶段循环动画 | 绿色 |
| GRAB | 按K2进入 | 分三步闭合抓取 | 红色 |

---

## 6. 核心功能

### 6.1 按键检测 (非阻塞消抖)

- 50ms 消抖窗口, 边沿触发 (上升沿)
- `Key_Update()` 每轮循环调用, 状态机方式工作
- `Key_IsPressed()` 一次性消费按下事件

### 6.2 展示动画 (双阶段循环)

| 阶段 | 参与舵机 | 帧数 | 行为 |
|------|---------|------|------|
| GROUP | ID1+3+4+5+6 | 5帧 | 同步开合, ID2 保持伸直 |
| ID2 | ID2 单独 | 4帧 | ID2 往复弯曲, 其余伸直 |

### 6.3 抓取动作 (分三步)

为避免手指碰撞, 按顺序执行:

```
步骤1: ID3/4/5/6 四指同步闭合 → 等 600ms
步骤2: ID1 拇指旋转到位     → 等 500ms
步骤3: ID2 拇指弯曲闭合
```

### 6.4 LCD 显示界面

```
┌────────────────────────────┐
│  FTServo  Hand (蓝底青字)   │  标题栏 Font16x24
├────────────────────────────┤
│  Status: DEMO (绿字)       │  状态行 (色区分)
│  ID:  1    2    3    4..   │
│  Pos: 800  800  512  700.. │  舵机位置表
│  TH1  TH2  IND  MID  ..    │  关节简称
│  Phase: ID1+3-6 group      │
│  Frame: 2   Speed: 1500    │  模式详情
├────────────────────────────┤
│  K1:Demo     K2:Grab       │  操作提示 (灰字蓝底)
└────────────────────────────┘
```

---

## 7. 可调参数

所有参数集中在 `main.c` 头部:

```c
#define POS_OPEN     900     // 手指张开极限 (0~1023)
#define POS_CLOSE    100     // 手指闭合极限
#define DEMO_SPEED   1500    // 动画速度 (×0.059=88.5rpm)
#define GRAB_SPEED   700     // 抓取速度 (低速=大扭矩)
#define SERVO_COUNT  6       // 舵机总数
```

- **posStraight[6]**: 伸直位置数组
- **posGrab[6]**: 抓取位置数组 (每个舵机单独设定)
- **demoFramesGroup[]**: 阶段0 动画帧
- **demoFramesID2[]**: 阶段1 动画帧

---

## 8. 新增 LCD 模块说明

### 8.1 文件清单

| 文件 | 行数 | 职责 |
|------|------|------|
| `Core/Inc/lcd.h` | ~25 | 显示界面 API (3个函数) |
| `Core/Src/lcd.c` | ~130 | 显示界面实现 (所有绘制逻辑) |
| `Core/Inc/bsp_ili9341_lcd.h` | ~160 | LCD 驱动头文件 |
| `Core/Src/bsp_ili9341_lcd.c` | ~590 | LCD 驱动 (HAL GPIO/FSMC + 绘图函数) |
| `Core/Inc/fonts.h` | ~22 | 英文字库头文件 |
| `Core/Src/fonts.c` | ~1010 | 英文字模 ASCII 8x16/16x24/24x32 |

### 8.2 关键适配 (标准库 → HAL)

野火官方 LCD 驱动基于标准外设库，本项目已完全适配 HAL:

- **GPIO 初始化**: `GPIO_InitTypeDef`(StdLib) → `GPIO_InitTypeDef`(HAL) + `HAL_GPIO_Init()`
- **FSMC 初始化**: `FSMC_NORSRAMInitTypeDef`(StdLib) → 直接寄存器写入 `FSMC_Bank1->BTCR[0/1]`
- **FSMC 读写**: 不变 (纯内存地址操作 `*(uint16_t*)0x60000000`)
- **中文字库**: 已移除 (不依赖外部 FLASH/SD 卡)
- **触摸驱动**: 未引入 (本项目不需要)

### 8.3 API

```c
// 初始化 LCD 硬件并显示启动画面
void LCD_Init(void);

// 标记显示需刷新 (状态/位置变化时调用)
void LCD_MarkDirty(void);

// 更新屏幕 (主循环每轮调用, 内部脏标记检查, 无变化直接返回)
void LCD_Update(int state, uint16_t pos[6], int phase, int frame);
```

---

## 9. 编译与烧录

1. 打开 `MDK-ARM/stm32f1.uvprojx`
2. 确保所有 `.c` 文件都在工程中 (Application/User/Core 组):
   - `main.c`, `stm32f1xx_it.c`, `stm32f1xx_hal_msp.c`
   - `bsp_ili9341_lcd.c`, `fonts.c`, `lcd.c`
3. 确认 Include Paths 包含: `../Core/Inc`
4. 编译 (F7) → 烧录 (F8)

---

## 10. 已知问题

| 问题 | 状态 | 备注 |
|------|------|------|
| ID3 舵机损坏 | 未修复 | 位置占位 512/224, 不会动 |
| 抓取力度不足 | 已缓解 | GRAB_SPEED 降至 700, posGrab 收紧; 3D打印件摩擦小, 建议贴橡胶垫 |
| VSCode linter 报错 | 可忽略 | Keil MDK 的 include paths 未配置到 VSCode, Keil 编译正常 |

---

## 11. 版本历史

| 日期 | 变更 |
|------|------|
| 2025.10 | 初始版本: 舵机 SyncWritePos 控制 + 状态机 |
| 2026.05 | 抓取改为 per-servo posGrab[] + 分步执行 |
| 2026.05 | 演示动画改为双阶段 (ID1+group → ID2 solo) |
| 2026.05 | 新增 ILI9341 LCD 显示 (标准库驱动 HAL 适配) |
| 2026.05 | LCD 逻辑拆分到独立 lcd.c/lcd.h |
