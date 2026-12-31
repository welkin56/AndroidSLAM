# 2026-12-30 录像独立成库：地图不再内嵌 rec，另存为只软引用（含 #2/#5）

## 动机

讨论 issue #2/#5 时发现 App 没有录像入口，且录像（`maps/<图>/rec/`、录制页的
`files/sessions/`）埋在目录里，导致：

- 另存为要整棵递归复制 `rec/`（可能几百 MB，在主线程做，#5）；
- 另存后 `curRecDir` 没跟着切、传给 `askKeepRun` 的仍是 A 的旧 base，删除会误删
  原地图 A 的轨迹和录像（#2）；
- 删地图会连带删掉原始录像；录制页的录像在页面上只有一行路径，App 里看不到。

结论：录像写完即不可变，不应属于某张地图。把原始数据独立成「录像库」，地图只按 id 引用。

## 改动

- `app/src/main/java/com/example/slamcapture/RecordingStore.kt`（新增）
  — 录像库根 `files/recordings/`。`newRecordingDir`（`yyyyMMdd-HHmmss[-n]`，`mkdirs`
  成功即占位）、`find`/`delete`（id 只允许目录名）、`referencedBy`（扫 `maps/*/traj/*.json`
  与 `map-*/*.json` 判断是否还有引用）、`migrateLegacy`（旧位置迁入，见下）。
- `app/src/main/java/com/example/slamcapture/SlamApp.kt`
  — `onCreate` 起后台线程调 `RecordingStore.migrateLegacy(this)`。
- `SessionWriter.kt` — 新增 `source` 字段（`capture`/`slam`），写进 `meta.json`。
- `CaptureActivity.kt` — 录制页目录改 `RecordingStore.newRecordingDir(this)`，不再写
  `files/sessions/session_*`。
- `MainActivity.kt`
  — 删 `curRecDir`，改 `runRecIds: ArrayList<String>`（本趟新建的录像 id，`startTracking`
  清空）。`startRecording` 用 `RecordingStore.newRecordingDir`，`source="slam"`；失败删空目录。
  — `writeRunMeta` 写 `"recordings": [id...]`，`"sessions"` 改为 `runRecIds.size`。
  — `askKeepRun`/`onDropTrajectory` 用 `runRecIds.size`，文案「录像」「保留录像」。
  — `discardAll`：删 traj/json 后按 `referencedBy` 决定是否删录像；仍被其它地图引用则
    保留并提示 `uiMessage`。「保留录像」（原「保留会话」）只删轨迹。
  — `runTrajFile` 加归属校验：只有 `base` 在当前 `sessionDir` 下才去 `map-<id>/` 找归档。
  — `askMapSave` 去掉「另存时连录像一起拷」勾选框，正文提示「录像在录像库，不随另存复制」；
    `saveMapAs(name)` 只拷 `session.json`/`map-*`/`traj/`，`copyTreeStrict` 严格抛错；
    失败删半截目标目录、保持原会话、弹「另存为失败」；成功切到 B 并返回 B 的 base，
    回调再 `askKeepRun(B base)`（修 #2）。
  — 新建图保存改名那支的 `askKeepRun` 改传 `curTrajBase ?: trajBase`（旧 base 同源 bug）。
  — 删 `nextSessionDir`/`sessionDirs`/`copyTree`、`MaterialCheckBox` import。
- `TrajectoryStore.kt` — 删 `recDir()`（地图目录里不再有 rec）。
- 迁移规则：`sessions/session_<ms>` → `recordings/<时间>`（`source=capture`）；`maps/<图>/rec/
  <runStamp>/session-M` → `recordings/<runStamp>-M`（`source=slam`）；`renameTo` 不拷数据，
  补 `meta.json` 的 `source`/`created`/`migrated_from`（写 tmp 后改名）；同挂载点内做完；
  空目录清理；失败保留原处下次重试；可重复调用（幂等）。

## 决策

- **采用：** 录像库放 `files/recordings/`（与 `maps/` 同级），地图 run json 只存 id 列表。
  **否决：** 把录像留在 `maps/<图>/rec/` 只在 json 里放相对路径——另存/改名/删图都会破坏
  路径，且录制页的录像无图可挂。
- **采用：** 另存为是复制地图元数据 + 共享同一批录像 id（软引用）。**否决：** 复制录像
  或移动录像（复制浪费空间与时间；移动会让 A 的 run json 引用断掉）。
- **采用：** 旧数据 `rename` 迁入而不是保留原地双读。代价：旧 App（v1.0）看不到迁走的录像
  （它本来也没有录像入口），且旧 App 再录制会写回旧位置，新 App 下次启动会再次迁入；
  旧 App 读带 `recordings` 的 run json 只正则取 `traj_points`，忽略未知字段，不会崩。
- **采用：** 删除录像前查 `referencedBy`；仍被别的图/趟引用就保留并提示。**否决：**
  无条件删 id（另存后的 B 流程会误删 A 还在用的录像，正是 #2 的同类问题）。
- **采用：** 「保留会话」改叫「保留录像」（录像已独立，会话一词不再贴切）。
- **采用：** `saveMapAs` 仍同步执行（只拷 KB 级文本），但用严格函数、异常回滚、失败弹窗；
  不再开后台线程/进度条——#5 的 ANR 根因（拷大目录）随架构消失。
- 与 issue #2/#5 的关系：#2 的「旧 base / curRecDir 未切」被「无 curRecDir + 传 B base +
  `runTrajFile` 归属校验」修掉；#5 的「主线程递归拷录像」被移除，失败处理保留。

## 验证

**已编译、真机验证通过（迁移、SLAM 内录制入库、另存为软引用）。其余见下待验证。**

```bash
$ ... ./gradlew :app:assembleDebug --console=plain
BUILD SUCCESSFUL
```

迁移真机验证（造的旧目录：`sessions/session_1767100000000/` 与
`maps/20261230-205021/rec/20261230-211133/session-1/`，安装后启动 App）：

```
files/recordings/20251230-210640/{cam0,imu0,meta.json}
files/recordings/20261230-211133-1/{cam0,meta.json}
files/sessions/（空）、maps/20261230-205021/rec/（已删除）
meta.json 增加：
  "source":"capture","created":"2025-12-30T21:06:40","migrated_from":"sessions/session_1767100000000"
  "source":"slam","created":"...","migrated_from":"maps/20261230-205021/rec/20261230-211133/session-1"
```

2026-12-31 真机验证（SLAM 内录制 + 另存为）：

```
files/recordings/20261231-161724  (54M, meta: source=slam, frames=263, imu=3520)
files/recordings/20261231-161735  (47M, meta: source=slam, frames=225, imu=3025)
A/map-3/traj-20261231-161720.json: "sessions": 2, "recordings": ["20261231-161724","20261231-161735"]
第二次跑（不录制）另存为 B=20261231-161823：
  B 目录无 rec/，B/map-3/traj-20261231-161720.json 的 recordings 与 A 完全相同
  B/map-4/traj-20261231-161804.json 与 A/traj 同名文件一致（"recordings": []）
maps 下没有任何 rec 目录；日志无异常
```

2026-12-31 真机验证（删除路径）：

```
# 3a 新图不另存、全部删除：16:20:28 新建 20261231-162028（带 SLAM 录制 242 帧），
#    16:20:38 不存图，16:20:42 丢弃这一趟 → recordings/ 下该目录已删，原有两段仍在
# 3b 录制页：16:20:58 录 20261231-162058（357 帧，source=capture，保留）；
#    16:21:18 再录 20261231-162118（181 帧）后放弃 → 该目录已删、无 .deleting 残留
```

2026-12-31 真机验证（共享引用保护，3c）：

```
16:23:08 录制 20261231-162308（带 SLAM，282 帧 / IMU 3920 条）
16:23:35 另存为新图 test-shared（A 的 traj/ 仍保留同一个 run json，引用该 id）
16:23:45 在 test-shared 流程「不保存 → 全部删除」：
  日志「录像仍被其它地图引用，保留：[20261231-162308]」
  test-shared 下 traj-20261231-162308.* 已删、无任何 162308 引用；
  recordings/20261231-162308 仍在；A/traj/traj-20261231-162308.json 仍在
```

未做（用户决定跳过）：另存失败注入（临时让 `copyTreeStrict` 抛异常）——失败路径按代码
走「删半截目标目录 + 弹另存为失败 + 保持 A 会话 + dropRun」，仅做了代码复核。

## 遗留

- 阶段 2（未做）：`EntryActivity` 加「录像」按钮 → `RecordingListActivity`（列表/统计/导出/
  删除 + 引用提示）；地图/趟内显示关联录像数量并可跳转；录制页结束后的「查看」入口。
- 阶段 3（未做，接口预留）：查看器（逐帧 + 播放 + 元数据）；暂只留 `RecordingStore.find`
  与列表行点击位。
- 旧 App 兼容：迁走的录像旧 App 看不到（无入口，仅「上一次」路径失效）；见决策。
- `RecordingStore.migrateLegacy` 只在 `SlamApp.onCreate` 跑一次；若迁移时 App 被杀，
  下次启动重试（幂等）。未做迁移进度提示（rename 很快）。
- issue #2/#5 的关闭：本次改动完成并真机验证后在两 issue 下说明并关闭。

## 回滚

重新打包前一版代码即可；已经迁进 `recordings/` 的数据不会自动搬回旧位置（如需回退需手工
把 `recordings/` 下的目录挪回 `sessions/` 或 `maps/<图>/rec/`）。代码层面回滚文件：
`RecordingStore.kt`（删）、`MainActivity.kt`、`CaptureActivity.kt`、`SessionWriter.kt`、
`TrajectoryStore.kt`、`SlamApp.kt`、文档与索引。
