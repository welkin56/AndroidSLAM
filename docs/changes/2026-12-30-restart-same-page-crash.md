# 2026-12-30 同一地图页结束后再次开始，首帧在 UpdateLastFrame 里 SIGABRT

## 动机

验证 issue #1 的「写失败」分支时（强制 `SaveAtlas` 返回失败），用户在**同一张地图页**里
结束 SLAM → 选「保留这一趟」→ 没有离开页面，10 秒后直接点「开始」，App 当场崩溃：

```
12-30 20:58:12.342  MainActivity: 内参（地图记录）...
12-30 20:58:12.343  MainActivity: SLAM 开始吃帧
12-30 20:58:12.746  [M5] 时间轴接续：偏移 -12.000 s（上一趟最后一帧 t=8.464）
12-30 20:58:12.771  Sophus ensure failed in function
  'void Sophus::SO3Base<Sophus::SO3<float>>::normalize() [Derived = Sophus::SO3<float>]'
  Quaternion (-6.97786e-07  1.79683e-08 -6.228683e-07 -1.10967e-07) should not be close to zero!
```

backtrace：`UpdateLastFrame()` ← `TrackWithMotionModel()` ← `Track()` ←
`GrabImageMonocular()`，进程 SIGABRT。与存图失败无关 —— 同一页结束后再次开始，
不管前面存图成没成功都会触发；A 测试没撞上是因为保存后回了入口页，重新打开地图走的是
`ReloadAtlasFrom()` → `Tracking::Reset()`（状态被重置）。

## 原因

`slam_engine.cpp` 的 `start()` 每趟开头调 `sys->ClearFrameTrajectory()`，把
`mlRelativeFramePoses / mlpReferences / mlFrameTimes / mlbLost` 四张表清空（为了让每趟
轨迹互相独立）。但同一页重新开始时 `Tracking` 的 `mState` 仍是上一趟的 `OK`、
`mLastFrame` 也还是上一趟最后一帧，于是第一帧直接进入 `TrackWithMotionModel()` →
`UpdateLastFrame()`，第一行：

```cpp
Sophus::SE3f Tlr = mlRelativeFramePoses.back();   // 空 list 上取 back()，未定义行为
mLastFrame.SetPose(Tlr * pRef->GetPose());
```

`Tlr` 是垃圾值，乘出来的旋转接近零，Sophus 的 `SO3::normalize()` 断言失败并 `abort()`。
`Track()` 末尾 `mCurrentFrame` 没位姿时也有同样的 `back()`（`Tracking.cc:2353`）。

## 改动

- `app/src/main/cpp/thirdparty/orb_slam3/src/Tracking.cc`
  - `UpdateLastFrame()`：先判 `mLastFrame.mpReferenceKF` 非空；`mlRelativeFramePoses`
    为空时跳过 `SetPose`，保留 `mLastFrame` 已有的上一帧位姿。
  - `Track()` 里 `mCurrentFrame.isSet()` 为假的兜底分支：外层加
    `!mlRelativeFramePoses.empty()`，空表时不再 push，避免对空表取 `back()`。
- `app/src/main/cpp/thirdparty/README.md`：修改清单加第 35 条。

## 决策

- **采用：** 在 `Tracking` 两处空表访问上加守卫。改动最小，不影响正常有表时的逻辑。
  **否决：** 不动 `ClearFrameTrajectory()` 调用——每趟轨迹独立（导出 / 地图显示 / 重置检测）
  依赖它，绕不开。
- **否决：** 清表时留一条假记录。会污染 `GetFrameTrajectory()` 导出的轨迹点数和坐标。
- **否决：** 同页重开时把 Tracking 整个 Reset。会丢掉上一趟建好的跟踪状态（`mLastFrame`、
  相对位姿），等于每趟重新初始化，体验和现在重新打开地图不同。
- **未做：** 同页重开时第一帧使用旧的 `mLastFrame` 位姿与上一趟相同的参考帧，效果等同
  「紧接着上一帧继续跟踪」，这是预期行为。

## 验证

**已编译、真机验证通过。**

```bash
$ ... ./gradlew :app:assembleDebug --console=plain
BUILD SUCCESSFUL in 20s
```

真机（同一张图上先跑一趟并覆盖保存，再留在本页点「开始」）：

```
21:11:43.952  [MAP] 开始存图 → ...20261230-205021.osa
21:11:43.956  Local Mapping STOP
21:11:44.018  Local Mapping RELEASE
21:11:44.019  [MAP] 存图完成
21:11:44.450  MainActivity: 保留这一趟：...traj-20261230-211133
21:11:45.869  内参（地图记录）...
21:11:45.870  MainActivity: SLAM 开始吃帧
21:11:46.272  [M5] 时间轴接续：偏移 -3.140 s（上一趟最后一帧 t=9.132）
（此后 10 s 正常出 KF #353…#392，中间 21:11:47 还触发了一次地图重置也正常恢复）
21:11:56.100  MainActivity: SLAM 停止吃帧（用户结束）
```

无 `Sophus ensure failed`、无崩溃，进程 pid 全程未变；第二轮结束后再次覆盖保存也成功
（21:11:56.808 开始 → 21:11:56.869 完成，61 ms）。

## 遗留

- 同页重开依赖上一趟的 `mLastFrame` 与参考帧仍有效；如果上一趟结束在 `LOST` 之类的状态，
  这次没覆盖，先观察。

## 回滚

只改 `Tracking.cc` 两处加 `thirdparty/README.md` 一行，回退这两处即可；本文件与
`docs/changes/README.md` 的索引行一并删掉。
