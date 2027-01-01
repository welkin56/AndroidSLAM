# 2027-01-01 代码审查问题修复（#1~#6）

## 动机

阶段 3 完成后收到一轮代码审查，列出 6 条新发现的问题（外加若干小项未纳入本次）：
录像库列表/详情在主线程遍历目录算大小、删除录像在主线程递归删、查看器解码任务无界堆积、
另存为后 `mapFile` 未更新、`SessionWriter.stop()` 在主线程 join 最长 5 秒、
标定档位/地图内参写盘非原子。按用户要求按序修到第 6 条，小项（原 #7）暂不处理。

## 改动

- `SessionWriter.kt` — `meta.json` 增加 `size_bytes`，在落盘线程收尾时统计一次（不含
  meta 自身）；新增 `stopAsync(onClosed)`：置 `running=false` 后用后台线程 join(5s) 再回调，
  不阻塞调用方；保留原同步 `stop()`。
- `RecordingStore.kt`
  - `info()` 优先读 `meta.size_bytes`，缺失（老录像）退回遍历目录并用内存缓存（按路径）避免重复扫。
  - `list()` 与 `migrateLegacy()` 判断 `.deleting` 改为 `contains`，兼容带时间戳后缀的残留名。
  - `delete()` 改为：先把目录 rename 成 `<id>.deleting` 移出列表，再在后台线程 `deleteRecursively`；
    同目录 rename 失败则退化为后台直接删原目录。
  - `migrateLegacy()` 启动时清理 `recordings/` 与旧 `sessions/` 下残留的 `.deleting` 目录。
- `RecordingListActivity.kt` — 删除确认后的日志改为「已转入后台删除」。
- `RecordingDetailActivity.kt` — 解码改为「只保留最新一帧」：`requestDecode` 只记录
  `decodeWanted/decodeWantedGen`，worker 循环（`decodeLoop`）一次解一帧、解完取最新请求；
  `decodeGen` 标记 volatile，过期结果仍丢弃；拖动/播放不再在单线程队列里堆过期解码任务。
- `MainActivity.kt`
  - `saveMapAs()` 成功后同步 `mapFile = <dst>/<dst.name>.osa` 并写回 intent extra，
    另存后内参来源、地图标签、`map_source`、进程恢复都指向新图。
  - 新增 `onSaveInstanceState` 保存当前 `mapFile`（`state_map_file`），`onCreate` 优先从
    savedInstanceState 恢复，盖过旧的 intent extra。
  - `stopRecording()` 改用 `stopAsync`，日志在落盘线程收尾后输出，界面立即恢复。
- `CaptureActivity.kt` — `stopRecording()` 改为异步收尾：立即切 ARMED 并刷新界面，落盘线程
  关闭后由 `finishRecording()` 回主线程做「保留/丢弃/计数日志」；`discardDir` 拆出
  `deleteAsync`，页面销毁后 executor 不可用时退回临时线程。
- `CalibProfile.kt` — `CalibStore` 新增 `writeAtomic()`（同目录 `.tmp` → `FileOutputStream`
  + `fd.sync()` → `renameTo` 覆盖），`save()` 与 `writeMapIntrinsics()` 都改走它。

## 决策

- **采用：** 大小写进 `meta.json` 而不是列表后台线程。理由：大小在写完那一刻就固定，
  写入点只有 SessionWriter 一处；老录像用缓存兜底一次即可，列表和详情都直接读字段。
- **采用：** 删除先 rename `.deleting` 再后台删。理由：与 `CaptureActivity.discardDir`
  同一套语义，列表立即消失、`.deleting` 被 `list()` 过滤、启动时兜底清理。
- **采用：** 查看器解码用「最新值 + 单个循环 worker」而不是扩大线程池。理由：永远只关心
  当前要显示的那一帧；一次最多多解一帧，不需要队列 / 取消 API。
- **采用：** 另存为后更新 `mapFile` + `intent` extra + `onSaveInstanceState`。理由：进程被
  杀后系统用启动 intent 恢复，光改 `mapFile` 和 `intent` 在重建路径下不够。
- **采用：** `stopAsync` 用后台线程 join 而不是改 writer 线程回调。理由：不改落盘线程的
  循环结构，调用点改动小；超时语义与原 `stop()` 一致（5s 后仍回调，调用方看 `threadAlive`）。
- **否决：** 给 `SessionWriter.stop()` 直接去掉 join 让调用方自己等。理由：两个调用方都需要
  「关闭后」的时机（丢弃删除、meta 才写完），回调形式更直接。
- **未做（原审查 #7）：** 录制失败删空目录、meta 补 `frames_failed`、分享 fallback、
  `contains` 改 JSON 解析、`summarize`/`refreshHistory` 主线程等，按用户要求本次只到 #6。

## 验证

**编译通过，真机最小验证通过（2027-01-01，重签 debug 包）。**
6 项改动已按项拆成 6 笔代码提交（+ 1 笔文档）。

```bash
$ ... ./gradlew :app:assembleDebug --console=plain
BUILD SUCCESSFUL in 25s
```

真机验证结果（最小高风险路径）：
1. 查看器（#3）：打开 `20261231-172023`（171 帧）、`20270101-155211`（150 帧），
   播放日志正常（`从帧 41 开始`），无崩溃/异常，用户确认拖动与播放正常；
2. 录制收尾（#1/#5）：新录的 `20270101-155211`（录制页，150 帧）、`20270101-155259`
   （SLAM 内，83 帧）`meta.json` 均含 `size_bytes`（28,524,761 / 15,905,766）；
   录制页录 269 帧后丢弃的目录 `20270101-155156` 已删除（异步收尾回调正常）；
3. 删除（#2）：`20261231-162308` 已从录像库删除，`find *deleting*` 无残留；
4. 另存为（#4）：另存为 `20270101-155310` 并成功存图，用户确认界面正常；
5. 标定保存（#6）只做代码复核，未单独真机测。

## 遗留

- 原审查 #7 的五个小项未做，留待下次。
- `SessionWriter.stop()` 保留但已无调用方（仅兜底）。

## 回滚

按文件还原到上一提交即可；无数据格式破坏性变更（`meta.json` 多一个可选字段 `size_bytes`，
老代码忽略它；`.deleting` 目录被启动清理）。
