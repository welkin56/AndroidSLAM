# 2026-12-30 存图改成临时文件 + 原子改名，并真正等建图线程停稳（issue #1）

## 动机

GitHub issue #1（FuYeqi，基于 `7ddea37` 静态审查）指出「覆盖保存」两处可能丢图：

1. `System::SaveAtlas` 二进制分支先 `std::remove` 旧 `.osa` 再直接开 `ofstream` 写；
   写失败、空间不足或进程中断后旧图已经没了，新文件也可能半截。流错误没检查，
   `SaveAtlasTo` 返回 `void`，`maybeSaveMap` 只靠 `catch(...)` 判成败 —— 写盘失败可能被
   当成成功。`SaveWaypoints` 早就是「写 `.tmp` → 检查 → `rename`」，存图这条主路径反而没有。
2. `System::SaveAtlasTo` 用
   `for (int i = 0; i < 200 && !mpLocalMapper->Stop(); ++i) usleep(1000);` 等建图线程。
   但 `LocalMapping::Stop()` 是给建图线程自己调用的：只要 `mbStopRequested && !mbNotStop`
   就立刻置 `mbStopped = true` 并返回 true。保存线程调它，第一轮就退出循环，等于**根本没等**，
   序列化可能与 `ProcessNewKeyFrame / 局部 BA` 并发。另外异常路径会跳过 `Release()`，
   `Run()` 里的 `while(isStopped())` 会把建图线程永久挂住。

裸读代码确认了以上全部，且「等待」这一条比 issue 描述的更彻底地失效。

## 改动

- `app/src/main/cpp/thirdparty/orb_slam3/include/LocalMapping.h` / `src/LocalMapping.cc`
  — 新增 `CancelStop()`：清 `mbStopRequested`，并一并清 `mbStopped`（超时与建图线程走到
  暂停点可能只差一拍；若已置停就没人再调 `Release`，会把线程永久挂住）。
  与 `Release()` 不同，它不碰 `mlNewKeyFrames`。
- `app/src/main/cpp/thirdparty/orb_slam3/include/System.h`
  — `SaveAtlasTo` / `SaveAtlas` 返回值 `void` → `bool`。
- `app/src/main/cpp/thirdparty/orb_slam3/src/System.cc`
  — `SaveAtlasTo`：`RequestStop()` 后轮询 `isStopped() || isFinished()`，上限 5 s；
  超时调用 `CancelStop()` 并放弃本次保存（不序列化、不动旧文件）；停稳后用作用域守卫
  `ReleaseGuard` 保证正常/异常路径都会 `Release()`；返回 `SaveAtlas` 的结果。
  — `SaveAtlas`：写到同目录的 `path + ".osa.tmp"`（即最终 `.osa` 加 `.tmp`），
  archive 先析构、`close()` 后查 `!ofs.fail()`，全部成功才 `std::rename` 替换；
  任一步失败删临时文件并返回 `false`，不再预先删旧 `.osa`。文本分支同样处理。
  异常用 `try/catch(...)` 转成 `false` 并清临时文件。
- `app/src/main/cpp/slam_engine.cpp`（`maybeSaveMap`）
  — `ok` 改为接收 `SaveAtlasTo` 的返回值，`catch(...)` 仍兜底。失败时后续
  `DropMergeRecords / savedPath / SaveWaypoints` 均不执行（原有逻辑不变）。
- `app/src/main/cpp/thirdparty/README.md` — 修改清单加第 34 条。

## 决策

- **采用：** 同目录临时文件 + `rename` 原子替换。同目录保证同一文件系统，`rename` 原子；
  失败时旧 `.osa` 保持原样，加载逻辑只认 `.osa`，残留 `.tmp` 无害。
- **否决：** 先写 `.bak` 再删旧文件。多一份大文件且回滚逻辑更绕；`rename` 已足够。
- **采用：** 保存线程只 `RequestStop()` + 轮询 `isStopped()`（同 `System.cc` 定位模式切换、
  `LoopClosing.cc` 的做法）。**否决：** 保存线程继续调 `Stop()`，那等于自己宣布已暂停。
- **采用：** 超时走新增的 `CancelStop()`；**否决：** 超时后直接 `Release()`。后者会
  `delete` 清空 `mlNewKeyFrames`，把还没处理的关键帧丢掉（issue 原文的提醒）。
- **采用：** 超时上限 5 s。理由：等的是「队列里积压关键帧逐个处理完 + 一次局部 BA」，
  200 ms（原值）不够；5 s 在真机上足够且用户能等（界面一直显示「正在保存地图…」）。
- **严格按 issue 范围：** 没有顺手给 `LoopClosing` 加暂停协议。考察时发现
  `CorrectLoop` / `RunGlobalBundleAdjustment` 也走 `RequestStop → 等 isStopped →
  Release`，我们停住 LocalMapping 后它可能把我们的停止当成自己的同步点，并在序列化期间
  改图位姿。这是上游设计层面的缺口，需要单独讨论，先记在遗留。
- **未做：** 给 UI 区分超时 / 写失败 / 改名失败三种原因（现在都显示同一句失败提示，
  具体原因在 logcat 的 `[MAP]` 行）。

## 验证

**编译通过；新建保存、覆盖保存、强制写失败、超时取消四条路径真机验证通过。**

```bash
$ wsl.exe -d Ubuntu-24.04 --cd /home/welkin/SLAMAPP/SlamCapture -- env JAVA_HOME=/home/welkin/Android/jdk-17 ./gradlew :app:assembleDebug --console=plain
BUILD SUCCESSFUL in 51s
```

真机日志（tag `slam`）：

```
# 新建图首次保存 20:51:19.670 → .769 约 99 ms；.osa 17,671,702 B，无 .tmp
# 覆盖保存 20:54:27.178 开始 → .180 Local Mapping STOP → .209 写 → .251 写完
#          → .255 Local Mapping RELEASE → .255 存图完成；.osa 换成 14,198,552 B，无 .tmp
# 再次覆盖 21:11:43.952 开始 → .956 STOP → 21:11:44.018 RELEASE → .019 完成（67 ms）
# 强制写失败（临时改 SaveAtlas 返回 false）20:58:01.637 开始 → .639 STOP
#          → .658 写 → .694 强制失败 → .696 RELEASE → .696 存图失败；
#          旧 .osa sha256 7113172a… 未变、mtime 仍 20:54、无 .tmp
# 超时取消（临时 kStopWaitMs=1）21:15:59.251 开始 → .252 LocalMapping 1 ms 内未停稳，
#   放弃本次保存 → 存图失败；失败后同页重新开始，正常出 KF #446~#483（39 个）
# 竞态：21:16:13.498 开始 → .500 Local Mapping STOP 与超时同毫秒（建图线程刚置停就被
#   CancelStop 清掉 mbStopped）；21:17:47 再开始正常出 KF #486~#622（90 个）
# 两次超时失败后 .osa sha256 仍为 6d844acf…、mtime 仍 21:11、无 .osa.tmp、无崩溃
```

改动经 `git diff` 逐行复核：返回值签名与调用点一致、`SaveAtlas` 仅被 `SaveAtlasTo`
与 `Shutdown` 调用、`CancelStop` 与 `Stop/Release` 同用 `mMutexStop`、临时文件路径与
最终路径同目录。强制写失败后「继续跑」那一步当时被同页重启崩溃打断（见
`2026-12-30-restart-same-page-crash.md`），修好崩溃后在超时分支里补齐了「失败后继续建图」
的验证。

## 遗留

- `LoopClosing` 没有暂停协议：回环修正 / GBA 在存图期间仍可能与序列化并发写图
  （`LoopClosing.cc:2337-2346` 最后也会 `Release` LocalMapping）。上游问题，另开单处理。
- `SaveAtlas` 每次都重算词袋文件校验和（`CalculateCheckSum`），存图耗时里有这一块，
  不在本次范围。
- 失败原因没有回传 UI，只能看 logcat。

## 回滚

一张提交撤掉即可；涉及文件：

- `app/src/main/cpp/slam_engine.cpp`
- `app/src/main/cpp/thirdparty/orb_slam3/include/LocalMapping.h`
- `app/src/main/cpp/thirdparty/orb_slam3/src/LocalMapping.cc`
- `app/src/main/cpp/thirdparty/orb_slam3/include/System.h`
- `app/src/main/cpp/thirdparty/orb_slam3/src/System.cc`
- `app/src/main/cpp/thirdparty/README.md`、`docs/changes/README.md`、本文件
