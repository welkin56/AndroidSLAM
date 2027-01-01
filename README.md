# SlamCapture

Android 上的单目惯性 SLAM 实时测距 App。

`Kotlin + CameraX + JNI + ORB-SLAM3 + OpenCV`，单目 + IMU，ARM64，Android 8.0+。

---

## 截图
<table>
  <tr>
    <td align="center"><img src="docs/images/Screenshot_2.jpg" width="230"><br><sub>首页</sub></td>
    <td align="center"><img src="docs/images/Screenshot_run.jpg" width="230"><br><sub>SLAM运行截图（一块砖实际约40cm）</sub></td>
    <td align="center"><img src="docs/images/Screenshot_1.jpg" width="230"><br><sub>SLAM功能页面</sub></td>
  </tr>
</table>


## 能做什么

| 功能 | 说明 |
|---|---|
| **实时测距** | 画面中心十字锁住一个地图点，直接读出相机到它的距离；同时给出世界坐标 |
| **钉点成链** | 把点钉住，测两点间的实际长度。同一条链共用一个锚点关键帧，段长是纯刚体量，不受位姿抖动影响 |
| **相机内参标定** | 9 步引导（5 正对 + 4 倾斜 30°），按对焦屈光度存成档位表，运行时插值注入 |
| **IMU 噪声标定** | Allan 方差，产出 `phone.yaml` 里的噪声参数 |
| **采集与复现** | 相机 + IMU 双流落盘，零丢帧；同一份数据可在 PC 上用 ORB-SLAM3 重跑对照 |
| **录像库与查看** | 录制页与 SLAM 内录制的录像统一存进录像库，可按来源筛选、按时间排序；逐帧浏览、播放、查看元数据与内参，长按导出 zip 分享或删除 |

## 现状

**这是一个核心链路已经跑通的实验平台，还不是稳定成品。**
在纹理充足、光照稳定且运动激励充分的场景中，可以完成单目惯性建图、实时测距、
钉点测长和标定。以下数字均来自当前开发机的真机日志，不代表其他机型或任意场景下的精度。

| 项 | 当前状态 |
|---|---|
| 单目惯性建图与跟踪 | 正常视野下可用，惯性初始化后恢复米制尺度；弱纹理或视野剧变时仍可能丢失 |
| 实时测距 | 可用。已有同一次钉点连续 50 秒读数零变化的记录；重复钉点组间差约 3~7%，绝对值仍受地图尺度影响 |
| 钉点折线测长 | 可用。同一条链共用锚点关键帧，段长不受相机位姿抖动直接影响，并随整图尺度修正同步更新 |
| 相机内参标定 | 9 步引导流程已真机跑通；同档连续 4 次标定的 fx 相对标准差为 0.73%，fx 绝对值尚待已知长度对照 |
| IMU 噪声标定 | App 内 Allan 白噪声计算与写回已真机验证；一次 15.3 分钟测试与 PC 标定结果相差 2~4%，游走项及运行时注入仍待完整验收 |
| 长时间运行 | **尚未优化**。内存占用会随运行时间持续增长，目前不适合长时间连续运行 |
| 丢跟踪后的恢复 | **不可靠**，5 秒内未恢复会重建地图，当前钉点随之清空 |

### 已知限制

1. **绝对精度仍受地图尺度限制。** 现有真机样本的系统尺度误差为 **−6.5%~+0.9%**，
   是当前最大的误差项。同一张图内读数相对稳定，但跨地图或重新初始化后的绝对读数
   不能直接比较。**已知长度校准尚未实现**，需要用一个固定尺寸的基准物标定当前地图的尺度。

2. **跟踪依赖场景纹理和足够视差。** 快速转视野、白墙或纯色桌面容易导致特征不足，
   实测宽锥内一度只剩 4~9 个特征点。两级视觉恢复曾完整实现并真机验证，但会出现
   「恢复一帧 → 下一帧再次丢失 → 清图」的连锁，效果比不改更差，因此未合并；
   完整实现保留在 `exp/lost-recovery` 分支。

3. **段长只接受真实地图点，平面估算只用于显示。** 用局部平面修改地图点深度的修正链
   已删除：实测段长极差从 0.5% 恶化到 8~23%。十字没有锁到地图点时，仍可能给出带
   `≈` 的平面兜底读数，但这类读数**不能钉点**；其绝对精度尚未用真值标定，新增门控
   也仍需真机回归。相关实验保留在 `exp/surface-depth` 分支。

4. **目前只在一台 arm64-v8a 设备上验证。** 内置内参和 IMU 噪声参数只适用于开发机；
   换机型即使能够运行，也必须重新完成相机内参和 IMU 噪声标定，否则测距读数不可信。
   相机—IMU 外参目前只处理了旋转，杆臂仍设为 0，旋转运动时可能引入额外误差。

更完整的实测数据、失败实验和回滚原因见 [docs/changes/](docs/changes/)。

## 技术栈

| 层 | 内容 |
|---|---|
| App | Kotlin，CameraX（`ImageAnalysis` 灰度流），`minSdk 26` |
| 桥接 | JNI，native 侧单线程 worker 串行消费帧，日志重定向到 logcat |
| SLAM | ORB-SLAM3，`IMU_MONOCULAR` 模式（`thirdparty/orb_slam3`，已针对 Android 裁剪） |
| 视觉 | OpenCV 4.x（`core` / `imgproc` / `features2d` / `calib3d`） |
| 优化 | g2o（惯性 BA） |

送入 SLAM 的图像固定 640×480。内参由 App 的标定档位按当前对焦
屈光度插值后经 JNI 注入 —— 详见 `docs/changes/2026-10-28-intrinsics-profile.md`。

## 构建

### 前置

- JDK 17、Android SDK 34、**NDK 26.1.10909125**
- `cmake` 3.22.1（Android SDK 自带）

两个依赖体积大，不进版本库，需自行准备：

```bash
# 1) OpenCV Android SDK 4.x，解压到下面这个路径
#    app/src/main/cpp/thirdparty/OpenCV-android-sdk/

# 2) Boost.Serialization（ORB-SLAM3 无条件链它，Boost 没有官方安卓包）
cd <repo> && ./tools/setup-boost-android.sh
```

### 编译与安装

```bash
./gradlew :app:assembleDebug
adb install -r app/build/outputs/apk/debug/app-debug.apk
```

### 词袋

`ORBvoc.txt`（139 MB）不进 git。先从 ORB-SLAM3 官方仓库的 `Vocabulary/` 取到，
然后用下面两种方式之一：

**debug 包：推到设备**

```bash
./tools/push-vocab.sh
```

**release 包：打进 APK**

```bash
./tools/prepare-release-vocab.sh   # 复制到 app/src/release/assets/（不进 git）
```

打出的 release 包首次启动会把词袋解压到 `files/` 下（约 5 秒，只做一次），
之后启动不再需要这一步。四处都没有时会明确提示缺什么。

## 目录结构

```
app/src/main/cpp/
  slam_engine.cpp      native 引擎：线程、帧队列、钉点、段长
  measure_center.cpp   测距核心：候选筛选、深度锁定、跳变判据、平面兜底
  orb_track.cpp        ORB-SLAM3 封装与位姿导出
  calib.cpp            内参标定：probe / commit / finish
  jni_bridge.cpp       JNI 入口
  thirdparty/          ORB-SLAM3 / DBoW2 / Sophus / g2o（含 fork 改动清单）

app/src/main/java/com/example/slamcapture/
  EntryActivity.kt     入口页：地图、录像、录像库、标定入口
  MainActivity.kt      主界面与状态机
  RecordingStore.kt    录像库：存储、列表、引用判断与旧数据迁移
  RecordingListActivity.kt    录像库列表（筛选、排序、导出、删除）
  RecordingDetailActivity.kt  录像查看器（逐帧、1× 播放、元数据）
  CalibActivity.kt     标定流程
  CalibGuide.kt        9 步引导的几何判据
  PreviewView.kt       预览与叠加层

docs/
  tutorial/            教程与设计说明（13 篇，讲「现在是怎么搭的」）
  changes/             改动记录（60+ 篇，讲「某天动了什么、为什么」）
  bugs/                踩过的坑（讲「这类问题长什么样、怎么查」）

tools/
  calibration/         标定与验证脚本（Python）
  setup-boost-android.sh
  push-vocab.sh        debug：把词袋推到设备
  prepare-release-vocab.sh  release：把词袋复制进 assets
```

## 文档

- **[docs/tutorial/ANDROID_SLAM_TUTORIAL.md](docs/tutorial/ANDROID_SLAM_TUTORIAL.md)** —— 主教程：
  七个阶段的目标、验收判据、排查手册
- **[docs/README.md](docs/README.md)** —— 三类文档的分工与索引
- **[app/src/main/cpp/thirdparty/README.md](app/src/main/cpp/thirdparty/README.md)** ——
  ORB-SLAM3 的 fork 改动清单（升级上游时要重放的改动），以及踩到的上游 bug
- **[docs/changes/](docs/changes/)** —— 每个决定的依据与真机实测数据，**包括失败和回滚**

## 许可

本项目**整体以 GNU GPL v3 发布**，全文见 [LICENSE](LICENSE)。

第三方组件与各自许可：

| 组件 | 许可 | 位置 |
|---|---|---|
| ORB-SLAM3 | GPLv3 | `app/src/main/cpp/thirdparty/orb_slam3/` |
| DBoW2 | GPLv3 | `app/src/main/cpp/thirdparty/DBoW2/` |
| Sophus | MIT | `app/src/main/cpp/thirdparty/Sophus/` |
| g2o | BSD | `app/src/main/cpp/thirdparty/g2o/` |
| OpenCV | Apache 2.0 | 需自行下载，不在此仓库 |
| Boost | Boost Software License | 需自行编译，不在此仓库 |

ORB-SLAM3 版权归 Universidad de Zaragoza 的 ORB-SLAM3 团队所有；本仓库对其的修改
是对 Android 平台的移植与适配，逐条记录在 `thirdparty/README.md` 里。
