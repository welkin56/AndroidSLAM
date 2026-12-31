# 2026-12-31 切换地图后投影内参不更新（issue #3）

## 动机

GitHub issue #3：同一进程里先开地图 A 再开内参不同的地图 B，测距的点/折线屏幕投影
可能仍沿用 A 的相机内参。调用链：`MainActivity` 加载地图内参 → `nativeSetIntrinsics` →
`setIntrinsics()` 更新 `Tracking` 和 `measure_center`（`updateIntrinsics`），但
`slam_engine.cpp` 里 `getPinned()` 用的 `gIntr` 只在首次 `!gIntr.ok` 时读一次
`cameraIntrinsics()`，之后永不失效 → 屏幕投影一直用第一张图的内参（三维段长与测距
模块不受影响）。

## 改动

- `app/src/main/cpp/slam_engine.cpp`
  - 新增 `invalidateProjectionIntrinsics()`（声明在 `setIntrinsics` 前，定义在 `getPinned`
    附近的匿名命名空间之外，避免内部链接对不上）。
  - `setIntrinsics()` 在 `updateIntrinsics(...)` 之后调用它，`gIntr.ok = false`。
  - `getPinned()` 重读内参成功时打印一行
    `[M6] 投影内参 fx=... fy=... cx=... cy=...`，便于确认换了图后真的重读。

## 决策

- **采用：** `setIntrinsics` 成功时把 `gIntr.ok` 置失效，下次 `getPinned` 重读。
  **否决：** 每次 `getPinned` 都调 `cameraIntrinsics()`——它是每帧高频路径，且要进
  measure 全局锁，没必要。
  **否决：** 让投影直接用 `measure_center` 的 `Intr` 单例——改动面大，收益相同。
- 保留一行重读日志而不是纯静默：这类缓存失效问题没有日志只能靠肉眼比像素，一行只在
  换图时打一次。

## 验证

**已编译、真机验证通过。**

```bash
$ ... ./gradlew :app:assembleDebug --console=plain
BUILD SUCCESSFUL
```

真机（同一进程 pid 16890，先开 `20261230-205021`，返回入口再开临时测试图 `test-intr`；
后者是把前者的 `session.json` 内参 fx 改成 450.0 的副本，测完已删）：

```
16:44:41.457  [M5] 内参注入 fx=429.034 ...
16:44:41.893  [M6] 投影内参 fx=429.034 fy=429.080 cx=316.459 cy=243.211
16:45:01.503  [M5] 内参注入 fx=450.000 ...
16:45:01.851  [M6] 投影内参 fx=450.000 fy=429.080 cx=316.459 cy=243.211
```

换图后 `getPinned` 重新读了内参（改前只会沿用第一次的 429.034）。

## 遗留

无。

## 回滚

撤掉 `slam_engine.cpp` 的三处改动（`invalidateProjectionIntrinsics` 声明/定义、调用、
重读日志可选保留）即可。
