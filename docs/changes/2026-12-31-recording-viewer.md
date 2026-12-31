# 2026-12-31 录像查看器（阶段 3）：逐帧 / 1× 播放 / 元数据

## 动机

阶段 2 的录像库列表只能长按导出/删除；点击一行只提示「查看功能暂未开放」。
录完的录像需要能直接在手机上确认内容是否有效：逐帧看灰度画面、按真实时间播一遍、
看 `meta.json`（帧数、掉帧、IMU 配对偏差、内参）是否正常。

## 改动

- `RecordingStore.kt` — 新增 `FrameRef(tsNs, file)`、`loadFrames(dir)`（解析
  `cam0/data.csv`，只保留 PNG 实际存在的帧，按时间戳升序）、`infoOf(ctx, id)`、
  `sourceLabel(source)`（列表和详情共用来源文案）。
- `RecordingDetailActivity.kt`（新）— 打开一条录像：
  - 顶部显示 id、时间、来源、强制开始、时长 / 帧数 / IMU 条数 / 大小；异常（掉帧、
    IMU 丢样本、配对 >5 ms）用错误色一行展示；
  - 中间黑底 `fitCenter` 显示当前帧（RGB_565，640×480 约 0.6 MB）；解码走单线程
    executor，每次请求带 `decodeGen`，过期结果丢弃；
  - 帧信息 `帧 i / N · +t s · ts ...`，`SeekBar` 拖动逐帧，上一帧 / 下一帧按钮；
  - 播放：主线程每 33 ms 用挂钟时间算目标帧（以当前帧时间戳为基准 + 经过时间），
    解码跟不上就跳帧保持 1×；播到结尾自动停，停在最后一帧再点播放从头开始；
    暂停 / 切后台（`onStop`）停止；拖动进度条会暂停；
  - 没有相机帧的录像显示「这段录像没有相机帧（可能只写了 IMU）」并禁用控制；
  - 「元数据」按钮在标题行右侧（原底部提示行已按反馈删除），点开把 `meta.json` 用
    `JSONObject.toString(2)` 展示在弹窗里。
- `activity_recording_detail.xml`（新）— 竖向布局：标题 + 元数据按钮 → 统计/警告 →
  画面（weight=1）→ 帧信息 → SeekBar → 三颗控制按钮。
- `RecordingListActivity.kt` — `openDetail` 改为启动 `RecordingDetailActivity`，不再提示占位。
- `AndroidManifest.xml` — 注册 `RecordingDetailActivity`（竖屏、configChanges 同其它页）。

## 决策

- **采用：** 播放按原始时间戳 1× 实时、允许跳帧，不做可调倍速。理由：看录像主要是确认
  连续性和丢帧，1× 足够；倍速按钮要处理时间轴与解码积压，留到以后需要时再加。
- **采用：** 一次性解析帧列表（`cam0/data.csv` 通常几百行），不在滚动时反复读文件。
- **采用：** 元数据放进按钮弹窗而不是常驻页面。理由：页面高度有限，主画面优先；
  JSON 原文最不容易漏信息。
- **否决：** 自己拼一个精简的「统计面板」替代 meta.json。理由：原始 JSON 已经包含
  `calib` / `note` 等全部字段，重排反而多一处维护。
- **未做：** IMU 六轴曲线、与轨迹/地图联动的回放、缩放/平移画面。按之前约定留给后续。

## 验证

**编译通过并装机（release 密钥重签的 debug 包）；真机已打开查看器，按反馈删除了底部提示行、
把「元数据」按钮移到标题行右侧。逐帧 / 播放 / 元数据弹窗未逐项记录验收结果。**

```bash
$ ... ./gradlew :app:assembleDebug --console=plain
BUILD SUCCESSFUL in 9s
$ adb install -r /tmp/slm/app-debug-release-signed.apk
Success
```

手机上 4 段录像（2 段 SLAM 内、1 段录制页、1 段带共享引用）可用于测试。

待逐项确认（当然后续若要改也可参考）：
1. 录像库点任意一行 → 进入查看器，标题/统计正确、首帧显示；
2. 下一帧 / 上一帧 / 拖动进度条，帧号与相对时间同步变化；
3. 播放 → 按钮变「暂停」，画面按 1× 动，到结尾自动停；再点播放从头开始；
4. 播放中拖动进度条会暂停；切后台再回来不会继续播；
5. 点「元数据」→ 弹窗显示完整 JSON（含 `calib`、`imu_gap_over_5ms` 等）；
6. 返回列表无异常。

## 遗留

- IMU 曲线 / 回放联动未做。
- 逐帧解码未做前后预取；快速连点拖动时以最后一次请求为准，无缓存。

## 回滚

删掉 `RecordingDetailActivity.kt`、`activity_recording_detail.xml`、Manifest 里的声明，
把 `RecordingListActivity.openDetail` 还原成 Toast；`RecordingStore` 的
`loadFrames` / `FrameRef` / `infoOf` / `sourceLabel` 可留可删（无副作用）。
