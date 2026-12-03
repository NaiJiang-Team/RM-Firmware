# 备份说明 · 2026-11-29 17:49

## 这份备份是什么

备份的是「圆环 + 终点停车 + 全白直行 + 选路旋转」这一版的完整代码。

- **基础提交**：`5896e3288e01e5683c5a28ea430d561c721c9b3a`（"更新日志"）
- **备份时间**：2026-11-29 17:49
- **编译状态**：通过，RAM 36.83% / FLASH 38112 B

## 包含的文件

```
_backup_2026-11-29_1749/
├── Core/Src/auto_state.c      状态机（含圆环三步、终点停车、判灯）
├── Core/Src/track.c           循迹（含圆环判定、全白保持上次转向）
├── Core/Inc/auto_state.h      状态枚举
├── Core/Inc/track.h           参数宏、函数声明
├── changes.patch              git diff，相对 5896e32 的全部改动
├── BASE_COMMIT.txt            基础提交 hash
└── README.md                  本文件
```

## 这一版实现了什么

| 功能 | 说明 |
|---|---|
| 起步 | 直行找线，压到起跑线并走出去后进入选路 |
| 选路 | 5 路全压连续 3 帧 → 问视觉 1/2/3 → 1/3 原地转，2 直行 |
| 主循迹 | 5 路加权 + PD，转弯自动减速到 40% |
| 全白直行 | 连续 5 帧全白 → 直行（不摆头） |
| 全白不打满舵 | 丢线时保持上一次的转向量（`s_last_turn`） |
| 直角 | 最外连续 2~3 路 10 帧 → 送车到全白 + 再送 10 帧 → 原地转到中间三路压线 |
| 圆环 | 中间 + 一侧最外 + 中间空，5 帧确认 → 往里拐 → 绕环 → 往外切 |
| 圆环排除 | 左右最外同时亮（合并点）不算圆环 |
| 终点停车 | 出环后（`s_goal_ok`）5 路全压连续 5 帧 → 停车 |
| 红绿灯 | 看到灯停车等绿灯，绿灯上升沿起步，隧道内循迹 |
| 兜底 | 60 秒总超时强制停车 |

## 怎么恢复（三种方式，任选）

### 方式 1：直接复制回工程（最快）

```bash
cd E:/stm32/git/RM-Firmware
cp _backup_2026-11-29_1749/Core/Src/auto_state.c Vehicle_Firmware/Core/Src/
cp _backup_2026-11-29_1749/Core/Src/track.c      Vehicle_Firmware/Core/Src/
cp _backup_2026-11-29_1749/Core/Inc/auto_state.h Vehicle_Firmware/Core/Inc/
cp _backup_2026-11-29_1749/Core/Inc/track.h      Vehicle_Firmware/Core/Inc/
```

### 方式 2：打补丁

```bash
cd E:/stm32/git/RM-Firmware
git apply _backup_2026-11-29_1749/changes.patch
```

### 方式 3：回到基础提交再打补丁

```bash
cd E:/stm32/git/RM-Firmware
git checkout 5896e3288e01e5683c5a28ea430d561c721c9b3a -- Vehicle_Firmware/Core
git apply _backup_2026-11-29_1749/changes.patch
```

## 注意

- 恢复后如果 CLion 开着这些文件，要 **File → Reload from Disk**，否则保存会把文件覆盖回去。
- `changes.patch` 里有全部改动，哪天想单独看某一处改了什么，直接搜文件名即可。
