# 遥控接收层改动说明

> 涉及两个仓：`rm-common`（源仓，解析层）+ `Heavy/Gimbal`（业务/装配层）。
> 主仓 `libs/rm-common` 是 submodule，**没有直接改**，需要你自己拉取后再编译。

## 一、编译前提

**先把 `libs/rm-common` 更新到源仓最新提交，否则 Heavy 编译不过。**
新代码用到了源仓新增/变更的三处：`VT13_Conversion()` 返回 `uint8_t`、
新增 `DR16_Frame_Is_Valid()`、`Remote_Pack_t` 里新增 `arm_angle` 并删掉了
`custom_ctrl` / `joints` / `ctrl_mousekey`。

## 二、0x0311 改成只传 7 个关节角度

`Remote_Pack_t` 里给 0x0311 用的成员从三个换成一个：

```c
struct
{
    float    angle[ARM_ANGLE_NUM];   // 7 个关节角度，rad（ARM_ANGLE_NUM = 7）
    uint32_t cnt;                    // 累计解包成功的帧数，可用于判链路存活
} arm_angle;
```

- 下标顺序与 `Custom-Controller/APP/Src/manipulator_comm.c` 的发送顺序一致：
  `0 yaw  1 pitch1  2 pitch2  3 pitch3  4 roll1  5 roll2  6 clamp(夹爪)`
- 当前按「数据段前 28 字节 = 7 个 float32 小端」解析，`VT13_CustomCtrl_Decode()`
  已删除（解包时直接解掉，不再做「先搬运再解码」两层）。
- 数据段不足 28 字节整帧丢弃，`angle[]` 保持上一帧内容，`cnt` 不加。
- 用 `memcpy` 而不是强转指针：packed 结构体里的 float 字段不保证 4 字节对齐，
  M4 上非对齐访问浮点会进 HardFault。

> 你说的「通信格式先别管」我按最直白的 7×float32 实现了，位置和字节序要改的话
> 只动 `remote_data.c` 里 `case IMAGE_LINK_CMD_CUSTOM_CTRL` 那一段即可。
> 注意 Custom-Controller 现在发的是「0xAA + seq + 7×int16(×1000) + CRC16」18 字节
> 的测试帧，和这里对不上，接真机前要统一成一边。

结构体大小：`Remote_Pack_t` 180 → **95** 字节，其中 `arm_angle` 32 字节。

## 三、撤销了「DR16 / VT13 统一」

结构体成员恢复成各管各的：

| 字段 | DR16 | VT13 |
|------|------|------|
| `rc.s1` / `rc.s2` | 正常写入 | **不写**，保持 0 |
| `rc.switch_toggle` | **清 0** | 正常写入（0左/1中/2右） |
| 四个功能键 / `mode_selection` | 清 0、不改 `mode_selection` | 正常写入 |

具体撤掉的东西：

- `VT13_DecodeRemoteFrame()` 里的 CNS→`s1` 映射、`s2 = 0`：删掉
- `DR16_Conversion()` 里 `s1`→`switch_toggle` 的反推：删掉，恢复成 `switch_toggle = 0U`
- `NO_BUTTON_PRESS` 宏、`BSP_USART_Init()` 里初始化 `mode_selection` 的那行：删掉
- 测试里的 `test_switch_unify()`：删掉

**没有撤的两处**（都跟"统一"无关，是独立的 bug）：

1. `Remote_Pack_Post_Process()` 保留，两个解码函数末尾都调。它只是把
   「16 个 `new_press_*` 拆位」和「`mode_selection` 归一」收到一处。
   VT13 的行为和原来完全一致；DR16 只是多了 `new_press_*`（原来是恒 0，
   `motor_config.c` 里的键鼠控制用不了）。
2. `DR16_Frame_Is_Valid()` 保留（见下）。

## 四、Heavy/Gimbal 改动

`BSP/Src/bsp_usart.c`：

1. `VT13_Buffer[VT13_RX_LEN]` → `VT13_Buffer[VT13_RX_BUF_LEN]`（21 → 512）。
   21 字节只够装一个遥控帧，0x0311 整帧 69 字节会被 DMA 从中间截断。
   三处 `HAL_UARTEx_ReceiveToIdle_DMA` 的长度参数同步改掉。
2. 回调里 `VT13_Conversion()` 的长度参数由常量 `VT13_RX_LEN` 改为实参 `Size`。
3. 只有 `rc_frames > 0` 才刷新 `Remote_Update_Time`。0x0311 以 75Hz 刷进来，
   原来会一直把「遥控器在线」顶住，导致 500ms 断联保护和输入衰减系数同时失效。
4. DR16 分支增加 `DR16_Frame_Is_Valid()`：DBUS 无帧头无 CRC，用 VT13 时 DBUS 口
   是悬空的，噪声帧照样能凑出 18 字节被解成随机摇杆值。判据是四通道量程
   200~1900 + `s1/s2` 只可能是 1/2/3。

`BSP/Inc/bsp_usart.h`：仅注释更新。

编译校验：用工程的 arm-none-eabi-gcc + `-fsyntax-only` 过了 `bsp_usart.c`、
`communication.c`、`mode_manager.c`、`motor_config.c`、`bsp_can.c`、`APP_Tasks.c`、`monitor.c`，
`-Wall` 无告警。

测试：`rm-common/tests` 下 `make check` 全绿，remote-protocol **83 项**。

## 五、为什么"只加在 DR16 上，VT13 的卡顿也好了"

卡顿不是靠 DR16 的长度校验修好的。真正起作用的是 `Remote_Input_Scale_Update()`
那段衰减系数 + `REMOTE_TIMEOUT_TIME` 放宽到 500ms——它读的是 `Remote_Update_Time`，
两种遥控器共用同一条时间戳。DR16 的 `Size` 校验只作用在 DBUS 那个串口分支，
你测 VT13 时它一次都不会执行。

## 六、需要你自己在 CubeMX 里改的

- **不建议手改** `Core/Src/usart.c` 和 `dma.c`，重生成会覆盖。
- 可选优化：`USART1`（图传）的 DMA 优先级目前是 `DMA_PRIORITY_LOW`，
  和 USART3/6、CAN、其余 DMA 全部同级（NVIC 也都在 5）。921600 是这里最快的链路，
  若以后还偶发丢字节，可在 CubeMX 里把 `DMA2_Stream2` 提到 `HIGH`、
  `USART1_IRQn` 抢占优先级降到 3~4。

## 七、没动的部分

- `APP/Src/communication.c`：按你说的没动。注意 `CAN_TX_DATA[6..7]` 上报的是
  `rc.s1` / `rc.s2`，用 VT13 时这两个值恒 0（不再做映射），底盘若靠它们判档位要自己处理。
- `mode_manager.c`：没动，仍按 `switch_toggle` 切模式，VT13 下正常。
- 残帧：一次空闲中断里被截断的尾帧直接丢弃，不做跨包拼接。遥控帧约 30~70Hz，丢一帧无感。
- 0x0310（下行 300 字节）：仍只识别、整帧跳过。

## 八、键盘按键字段：去掉 `new_` 前缀，并归位到 `key` 下

原来这 16 个键盘标志放在 `mouse` 结构体里，语义不对，现在挪到 `key` 下
（键盘的 16 位位图 `key.v` 就在那儿），命名同时去掉 `new_` 前缀：

| 原来 | 现在 |
|---|---|
| `mouse.new_press_w/s/a/d` | `key.press_w / press_s / press_a / press_d` |
| `mouse.new_press_shift`、`new_press_ctrl` | `key.press_shift`、`key.press_ctrl` |
| `mouse.new_press_q/e/r/f/g/z/x/c/v/b` | `key.press_q / press_e / press_r / press_f / press_g / press_z / press_x / press_c / press_v / press_b` |

`mouse` 现在只剩鼠标自己的东西：`x / y / z / press_l / press_r / press_mid`。

几个命名上的注意点：

- `key.v` 是**整张 16 位位图**，`key.press_v` 是**字母 V 键**，两者不是一回事。
- `key.press_r` 是字母 R 键，`mouse.press_r` 是鼠标右键，分属两个结构体，不会再撞名
  （上一版为了避让起过 `press_r_key` 这种别扭名字，现在改回来了）。
- 16 个字段一个没删，留着以后用。

同步改的调用点：
- `APP/Src/motor_config.c`：`key.press_w / press_s / press_a / press_d`
- `APP/Src/mode_manager.c`：`key.press_f / press_r / press_b / press_z / press_ctrl`
- `rm-common/tests`：4 处断言

`Remote_Pack_t` 总大小仍是 95 字节（`mouse` 26→9，`key` 2→18，只是搬家）。
其余工程（`Clamp`、`Custom-Controller`）对这批字段零引用，不受影响。
