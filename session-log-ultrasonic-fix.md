# 超声波测距不稳定 — 修复会话记录

> 日期：2026-05-19 | 项目：第十五届蓝桥杯单片机国赛（STC15 IAP15F2K61S2 @ 12MHz）

---

## 一、初始问题

超声波测距非常不稳定，读数跳动严重。

### 第一轮分析（4 个根因）

| # | 问题 | 文件 | 说明 |
|---|------|------|------|
| 1 | `Delay12us()` 时序错误 | hardware.c | STC15 默认 1T 模式，原 `i=33` 实际延时仅 ~7μs，TX 脚发出 ~70kHz 而非 40kHz，换能器无法谐振 |
| 2 | 单次测量无滤波 | hardware.c | `GetDistance()` 只测一次就返回，无平均/中值滤波 |
| 3 | `while(RX==1)` 期间 PCA 中断干扰 | — | PCA ISR 每 1ms 执行 `DisplaySingleDigit()`，操作 P0/P2 产生抖动 |
| 4 | 浮点运算 `*17.0/1000` | hardware.c | 8051 上浮点慢且拉入浮点库 |

### 第一轮修复

- `Delay12us()`: `i=33` → `i=52`，NOP 2→3 个，延时 ≈12.5μs ⇨ 40kHz
- 新增 `GetDistanceRaw()`（原始单次测距）+ `GetDistance()`（5 采样滑动窗口中值滤波）
- `t*17.0/1000` → `(t * 17UL) / 1000`
- 新增 `BlindZoneDelay()` ~200μs 盲区延时（**后来移除**）

---

## 二、测试结果暴露的 Bug

用户上传了蓝桥杯测试结果（10 项测试，3 正确 / 7 错误）。

### 测试错误逐项分析

| 序号 | 预期 | 实际 | 根因 |
|:---:|------|------|------|
| 38 | E3 56 | E3 50 | 距离偏低 ~10%（`BlindZoneDelay` 改变了测距时序） |
| 39 | E3 78 | E3 71 | 同上 |
| 40 | # → (148,100) | (148,107) | 位置计算偏差 |
| 43 | ? → Wait | Idle | **状态机 Bug**：`willArrival` 未清除 |
| 44 | E3 20 | E2 -- | 同上 — 状态机被污染，显示错误的界面 |
| 45 | E3 45 | E2 -- | 同上 |
| 46 | E1 25.1 | E2 -- | 同上 |
| 50 | # → (40,54) | (6,8) | speed 仅在 `deviceMode==1` 时更新 ⇨ NE555 读数为 0 时保留旧值 |

### 第二轮修复

| 修改 | 文件:行 | 说明 |
|------|---------|------|
| 移除 `BlindZoneDelay()` | hardware.c:60-70 | 它在 Transmit 和 TR1 之间插入 ~200μs 延时，破坏了原始测距时序 |
| `willArrival=0` 三处 | main.c:148, 337, 338 | 避障进入等待、S4 切换状态时均清零，防止状态机污染 |
| 移除 `if(deviceMode==1)` | main.c:144-146 | speed 始终从最新 ne555 值计算，消除竞态 |
| 回退速度公式 | main.c:145-146 | 确认原公式 `PI*_R*ne555/100 + _B*10` 是正确的——因 `speed` 存储的是 V×10（用于数码管小数点显示） |

---

## 三、关键设计决策

### speed 存储 V×10 而非 V

```c
// speed = 671 表示 67.1 cm/s
// 公式: PI * (_R/10) * ne555 / 100 * 10 = PI * _R * ne555 / 100
// B * 10: B 直接存储, speed 存 V×10
speed = PI * _R * ne555 / 100.0 + _B * 10;

// Forward() 每 100ms 调用, step = speed/100 = V/10 cm ✓
step = (float)speed / 100.0;
```

### 中值滤波设计

```c
#define DIST_FILTER_SZ 5

unsigned GetDistance() {
    static unsigned buf[5] = {0};   // 滑动窗口
    static unsigned char idx, filled;
    
    raw = GetDistanceRaw();          // 原始单次测距
    if (raw > 0 && raw < 400) {      // 剔除异常值
        buf[idx] = raw;
        idx = (idx + 1) % 5;
        if (filled < 5) filled++;
    }
    // 冒泡排序取中值
    return sortBuf[filled / 2];
}
```

---

## 四、待验证问题

1. **NE555 计数器 #50**: 测试中 `ne555=0` 导致 speed 仅依靠 B 参数。需检查硬件——竞赛板的 NE555 跳线/拨动开关是否使能、频率发生器到 P3.4 的物理连接
2. **距离精度 #38/#39**: 若仍有系统偏差，可能是 STC15 内部 RC 振荡器偏离 12MHz。可用示波器量时钟，按实际频率微调延时参数或距离公式
3. **`Delay12us()` 的 `i` 值**: 如需精调，用示波器量 TX 脚波形，使频率落在 40kHz ± 2kHz 范围

---

## 五、修改文件清单

| 文件 | 修改内容 |
|------|----------|
| `hardware.c` | `Delay12us()` 校准、新增 `GetDistanceRaw()`、`GetDistance()` 中值滤波、移除 `BlindZoneDelay`、整数运算 |
| `main.c` | 移除 speed 更新的 `deviceMode==1` 条件、`willArrival` 三处清零 |

**main.c 无需改动调用方** — `GetDistance()` 函数签名保持不变。

---

## 六、竞赛板配置备忘

```
IAP15F2K61S2 内部振荡器: 12MHz
键盘模式 J5: KBD（矩阵键盘）
扩展方式 J13: IO 模式
串口: 9600bps, 8N1
起始坐标: (0, 0)
初始参数: R=1.0, B=0
初始状态: 空闲, 坐标界面
```
