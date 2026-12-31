# 2026-12-31 录像库入口与列表页（阶段 2）

## 动机

阶段 1 把录像从地图目录拆成独立的 `files/recordings/<id>/` 库，但 App 里没有任何入口：
既看不到有哪些录像，也没法导出或删除，只能靠 `adb pull` 翻路径。
另外 `MainActivity` 结束弹窗和录制页状态栏还显示录像库的绝对路径，用户拿不到操作入口。

## 改动

- `RecordingStore.kt` — 新增 `mapRecordingIds(mapDir)`：扫一张地图目录下 `traj/*.json`
  与 `map-*/*.json` 的 `recordings` 数组，去重返回；供按地图筛录像用。
- `RecordingListActivity.kt` — `intent()` 加 `mapDir` 参数（`EXTRA_MAP`）：只显示该地图引用的
  录像（并集本趟 `runRecIds`），列表标题变「本图录像」；顶栏加来源筛选芯片
  （全部 / 录制页 / SLAM 内）与时间排序芯片（最新 ↓ / 最早 ↑），空状态按「没有录像 /
  本图无录像 / 当前筛选无结果」分别给文案。
- `activity_recording_list.xml` — 加筛选与排序芯片行（复用 `bg_chip` / `bg_chip_selected`）。
- `EntryActivity.kt` — 地图长按菜单：该图有录像时第一项加「录像（N 段）」，跳到录像页并限定本图。
- `MainActivity.kt` / `activity_main.xml` — 抽屉「地图」区加「本图录像」按钮，
  按当前 `sessionDir` 跳录像页（带本趟 `runRecIds`）。
- `RecordingStore.kt` — 新增 `RecordingInfo`、`list(ctx)`（读 `meta.json`，字段缺失容错，
  按时间倒序）、`referencingMaps(ctx, id)`（返回引用该录像的地图目录名）、
  `zipDir(src, dst)`（相对路径打包，失败删半截 zip）。
- `RecordingListActivity.kt`（新）— 录像库列表：每行显示时间、来源（录制页 / SLAM 内）、
  强制开始、时长 / 帧数 / IMU 条数 / 大小；掉帧、IMU 丢样本、配对 >5 ms 单独一行错误色提示。
  顶部显示段数 + 总占用。点击行进 `openDetail(id)`（查看器接口，现只提示）；
  长按弹「导出 / 删除」。
  - 导出：后台线程打 zip 到 `files/share/recording-<id>.zip`（只留最近一份），
    完成后用 FileProvider + `ACTION_SEND` 系统分享；开始前清掉旧导出包，失败删半截。
  - 删除：`referencingMaps` 非空时弹窗列出被哪些地图引用并提醒；确认后删目录、刷新。
  - `EXTRA_HIGHLIGHT` 传入的 id 行加 2dp 主色描边，供跳转时定位。
- `activity_recording_list.xml`、`item_recording_row.xml`（新）— 版式照标定档位列表。
- `activity_entry.xml` / `EntryActivity.kt` — 入口页「新建地图」与「录制模式」并排一行
  （三按钮同排时「录制模式」会折成两行）；底部一行改放「录像 / 标定」两颗，
  `btnRecordings` 进录像库。
- `MainActivity.kt` — 结束弹窗「本趟录像 N 段」处加中性按钮「查看录像」，带本趟 id 跳列表；
  通过 `registerForActivityResult` 回来后重新弹「保存这一趟？」，不丢当前选择。
  去掉原来显示的录像库绝对路径。
- `CaptureActivity.kt` / `activity_capture.xml` — 状态栏「上一次：<绝对路径>」改为
  「已保存到录像库：<id>」，并加「查看录像库」文字按钮（有 `lastSessionDir` 才显示）跳列表。
- `AndroidManifest.xml` — 注册 `RecordingListActivity`（`singleTop`、竖屏、configChanges 同其它页）。
- `res/xml/file_paths.xml` — 注释补上录像导出的 zip 也走 `share/`。

## 决策

- **采用：** 导出 = zip 到 `share/` + 系统分享。理由：目录里上百个 PNG 不能直接 `ACTION_SEND`；
  `share/` 已被 FileProvider 暴露（标定板 PNG 在用），复用即可；不引新权限/新存储位置。
  导出一次只允许一段，期间长按会提示「正在打包」。
- **采用：** 删除仍由用户显式长按触发，但弹窗把引用地图列出来。理由：阶段 1 定了
  「录像可被多张地图引用」，删除是全局操作，必须让用户看到影响面。
- **采用：** 结束弹窗的「查看录像」用 `registerForActivityResult` 回来后重弹原对话框。
  理由：中性按钮点下去会直接 dismiss，不处理就丢了「保存 / 不保存」的选择。
- **否决：** 首页三颗按钮（录制模式 / 录像 / 标定）挤同一行。理由：真机看「录制模式」
  文字折成两行，改成与「新建地图」并排、底部只放「录像 / 标定」两颗。
- **否决：** 把录像库做进地图列表或单独 Tab。理由：录像不归地图所有（录制页的录像没有地图，
  另存后两张图共享同一个 id），独立入口才和模型一致。
- **否决：** 在地图列表行显示关联录像数。理由：要为每张图扫全部 run json，收益不抵成本；
  从结束弹窗和录制页的关联跳转已覆盖常用路径。
- **采用：** 地图关联录像按「扫 run json 的 `recordings`」判定，不在目录里存索引文件。
  理由：run json 是唯一写入点，没有额外一致性要维护；地图改名只改目录名，json 内容不受影响。
- **采用：** 地图入口和 SLAM 抽屉都跳同一个列表页，通过 `EXTRA_MAP` 限定范围，不另开页面。
  理由：筛选、排序、导出、删除逻辑只此一份。
- **未做（按用户决定）：** 查看器（逐帧 / 播放 / 元数据）留到阶段 3，点击行只留 `openDetail` 接口。

## 验证

**编译通过，真机逐条验证通过（2026-12-31，release 密钥重签的 debug 包）。**

```bash
$ ... ./gradlew :app:assembleDebug --console=plain
BUILD SUCCESSFUL in 28s
$ adb install -r /tmp/slm/app-debug-release-signed.apk
Success
```

启动 `EntryActivity` 进程存活（pid 2832）、logcat 无崩溃。
手机上现有 4 段录像：`20261231-161724`、`20261231-161735`、`20261231-162058`、`20261231-162308`。

真机验证清单（均通过）：
1. 入口页「新建地图 / 录制模式」一行、底部「录像 / 标定」一行，文字不折行；
2. 点「录像」→ 列表 4 段、总占用、各字段与异常标记；
3. 来源筛选（全部 / 录制页 / SLAM 内）条数正确；时间芯片切换升/降序；
4. 长按有录像的地图（如 `20261230-205021`）→ 菜单有「录像（N 段）」→ 进去只显示该图的录像；
5. SLAM 抽屉「本图录像」→ 只显示当前地图关联的录像（含本趟新录的）；
6. 长按一段 → 导出 → 出现分享面板、zip 生成在 `files/share/`、无残留半截；
7. 长按 `20261231-162308` → 删除弹窗提示被 `20261230-205021` 引用；取消不删，确认后删除并刷新；
8. 点击一行 → 提示「查看功能暂未开放」；
9. 跑一趟带录制 → 结束后「查看录像」能高亮本趟录像，返回后重新弹「保存这一趟？」；
10. 录制模式录一段 → 状态栏显示「已保存到录像库：<id>」，「查看录像库」按钮可点开且高亮该行。

## 遗留

- 查看器（阶段 3）未做；`RecordingListActivity.openDetail` 是接口。
- 导出的 zip 留在 `files/share/recording-<id>.zip` 直到下次导出才清；不自动删。
- 列表 `dirSize` 每次 `onStart` 遍历目录算大小，录像多、文件多时会慢一点（当前数量可接受）。

## 回滚

删掉新增的两个布局、`RecordingListActivity.kt`、`item_recording_row.xml`、
`activity_recording_list.xml` 与 Manifest 里的 activity 声明；把 `EntryActivity` / `MainActivity` /
`CaptureActivity` / `activity_entry.xml` / `activity_capture.xml` / `RecordingStore.kt` 还原到
本提交之前的版本即可（数据格式未变，无迁移）。
