# 2026-12-31 IMU 就绪判定要求加速度计与陀螺仪都出数（issue #4）

## 动机

GitHub issue #4：`ImuCollector.ready` 只看 `lastSampleNs`，而它只由加速度计回调更新；
陀螺仪回调才负责配对与落盘。于是「加速度计在出数、陀螺仪无回调」时录制页仍显示
「就绪，可以开始录制」，`beginRecording()` 也不会把本段标成强制开始，可能录出一段
没有 IMU 的废数据。另外准备阶段还没挂 writer / onSample，陀螺仪回调提前 return，
状态根本无从观测；`registerListener` 的返回值也没检查。

## 改动

- `app/src/main/java/com/example/slamcapture/ImuCollector.kt`
  - `lastSampleNs` 拆成 `lastAccelNs` / `lastGyroNs`；`ready` 要求两路都非 0 且都在
    `STALE_NS`（500 ms）内。
  - 陀螺仪回调在 `newestAccel == null` 和「无 writer/onSample」两个提前返回**之前**
    先更新 `lastGyroNs`，首次出数打 `陀螺仪已出数`。
  - 注册改成 `register()` 辅助：逐路检查 `registerListener` 返回值，高速率注册失败或
    `SecurityException` 时单独退到 200 Hz，仍失败打 `Log.e`。

## 决策

- **采用：** 两路都新鲜才算 ready。陀螺仪回调是配对与写入的驱动，只有加速度计不能算
  就绪。**否决：** 改成看「有没有配对样本」——准备阶段还没 attach writer，永远不就绪，
  录制页会一直显示强制开始。
- **采用：** 陀螺仪时间戳放在所有提前返回之前更新，否则准备阶段观测不到它是否出数。
- **采用：** 每路单独回退 200 Hz 并检查返回值；**否决：** 两路共用一次 try/catch（原来
  那样一路没权限会把两路都重注册，且返回值丢失）。
- `CaptureActivity` 的按钮文案 / `imuGaveUp` / 预热逻辑都走 `imu.ready`，无需改动。

## 验证

**已编译、真机验证通过（日志确认两路各自出数；未做「屏蔽陀螺仪」注入测试）。**

```bash
$ ... ./gradlew :app:assembleDebug --console=plain
BUILD SUCCESSFUL
```

同一进程两次准备 SLAM（pid 16890）：

```
16:44:41.474  I/ImuCollector: 陀螺仪已出数
16:44:41.497  I/ImuCollector: IMU 已出数，冷启动耗时 57 ms
16:45:01.517  I/ImuCollector: 陀螺仪已出数
16:45:01.524  I/ImuCollector: IMU 已出数，冷启动耗时 38 ms
```

两路都各自出数才会 `ready`；「只有加速度计时显示未就绪」这一步未构造硬件故障，按代码逻辑
（`ready` 同时检查 `lastAccelNs` 与 `lastGyroNs`）确认。

## 遗留

无。

## 回滚

还原 `ImuCollector.kt` 的改动即可。
