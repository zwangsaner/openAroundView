# OpenSurroundView 2.0 座舱构建与验收

座舱面向 Linux x86_64 和 Android ARM64，支持独立部署算法服务和 Isaac Sim 硬件在环测试。本文的目标与实测记录分开，未通过验证的能力不能作为量产功能使用。

## 设计决策

- Flutter 和 Dart 负责自适应横屏、日夜主题、局部背景模糊 Dock、预警胶囊、泊车布局、双区空调抽屉、四路录像与回放。状态管理优先考虑 Riverpod。无车辆控制接口时明确标识模拟，驻车才允许回放。
- C++17 新模块负责车辆快照、泊车优先级、预警、录像、相机与场景控制。沿用现有标定、运动补偿、透明底盘、轨迹、车身信号、传输和硬件后端。原有库维持原语言版本。C ABI 使用定宽类型、版本、尺寸、能力位、帧号、时间戳和明确的生命周期。图像不经过 Dart。
- 车模使用 GLB 与 Filament，验证清漆、金属度、粗糙度、玻璃、轮胎、灯光、接触阴影和 HDR 环境 IBL。保持底盘轮廓、轮组和标定坐标一致。展厅与泊车共用相机参数，支持拖动、惯性、缩放、复位、正交鸟瞰和双视口轮毂。自动倒车和紧急预警抢占动画。
- 先验证统一场景中自定义无光照碗面材质与 NV12 纹理互操作。若不能保留实时链路，在展厅与环视间切换，AVM 继续使用专用 GL/GLES 着色器。相机影像不应用展厅曝光、景深、光晕或大面积模糊。禁止把过期历史显示为实时画面。
- Linux 用 FlTextureGL，Android 用 SurfaceProducer。平台处理纹理所有权、同步、重建和后台恢复。区分 CPU 回读、GPU 内复制、网络复制和屏幕扫描。Linux 优先保留 NVDEC，Android 验证 MediaCodec。录像优先评估 H.264 直接封装，保留现有回放格式兼容性。
- Linux 和 Android 共用 Flutter 界面和原生运行时。平台层负责窗口、纹理和媒体接口。空调与车辆状态模拟仅供演示。

## 实施与验收

| 阶段 | 交付和退出条件 |
| --- | --- |
| 0 基线和可行性 | 固定现有四路样本与校准文件，在 Linux 和 Android 真机上验证 Filament、Flutter 外部纹理和 AVM 的接口及限制 |
| 1 原生解耦 | 渲染器、运行时、C ABI 可不链接 Qt 独立构建，状态机和资源生命周期可测试 |
| 2 渲染 | 车模灯光、相机过渡、碗面、单路原始及校正、前后轮、底盘、轨迹与雷达逐项核对 |
| 3 HMI | 主页、泊车、空调、录像、日夜模式和交互覆盖现有功能 |
| 4 平台 | Linux GPU、Android ARM64 真机、板端服务、Isaac Sim、断流、重连、前后台切换分别验证 |
| 5 回归 | 对照图像和延迟分布，完成资源泄漏检查、至少两小时压力测试、部署文档和目标设备验收 |

## 性能基准

使用 [City Demo](avm.md#nvidia-city-demo-交通场景) 复测 Flutter 座舱时，保持输入、链路、图层、时钟和计时起止点一致。记录冷启动、稳态 P50/P95/P99、丢组、超 33 ms 次数和 CPU 回读数。区分提交绘制和实际换帧。目标是 AVM 30 FPS，长期平均延迟不超过 33 ms，主视频无 CPU 回读，交互 60 FPS。Android 单列，离线截图不能替代真机或硬件在环验收。

## 实施记录

2026-12-13。Linux 和 Android ARM64 使用同一套 Flutter 座舱。Linux 支持四路数据接入，Android 测试包提供内置采样。

| 项目 | 已实现 | 验证边界 |
| --- | --- | --- |
| 场景与车模 | [资源编译器](../tools/avm/pack_cockpit.cpp) 复用 GLB 解析、车辆几何、鱼眼标定、碗面和校正查找表。展厅使用 [Filament](../src/rendering/filament/Showroom.cpp) 的金属清漆、程序化 HDR 立方贴图、IBL 和地面软阴影。 | 内置小米 YU7 和可选 Taycan 的展厅、环视共用[车漆色值](../src/rendering/VehicleFinish.h)。环视只对标注的车漆和玻璃计算环境反射，外部未标注材质保留原色。桌面演示在 1280×720 及以下对展厅车模层做 2 倍宽高的超采样。 |
| 环视 | [专用 GL/GLES 渲染器](../src/rendering/avm/Scene.cpp) 支持轨迹、雷达、旋转、鸟瞰、双轮、原图、校正、广角、分屏和四宫格。相机使用临界阻尼弹簧。 | 展厅与泊车切换渲染路径。实时图像保留标定与原始色调。轮组使用独立视口，未做所有模式间的连续单镜头过渡。 |
| 平台 | [C ABI](../src/bindings/osv_api.h) 仅交换版本化状态和控制命令。Linux 的 [FlTextureGL](../cockpit/linux/runner/osv_texture.cc) 在光栅线程使用共享 EGL 上下文和 GL 同步对象。Android 的 [SurfaceProducer](../cockpit/android/app/src/main/kotlin/org/opensurroundview/osv_cockpit/MainActivity.kt) 与 [EGL](../src/platform/android/AndroidSurface.cpp) 在独立线程对接。 | Linux 实测 Mesa 可直接共享。NVIDIA 跨桌面 OpenGL 和 GLES 时用 EGLImage 连接展厅颜色纹理。已在 Android 真机上验证内置演示场景。 |
| 输入与历史 | Linux 复用 Processor、BoardClient、车身信号、分组时间、地面场景、历史有效性和 NV12 纹理。只发布配对完成的相机组。500 ms 未更新时清除有效状态并停止显示旧图。连接异常后重建会话。 | Linux 已测四路 AVI 和本机 CPU 服务。Android 当前只提供内置采样，未接入板端实时流。没有历史覆盖的区域保持不透明。 |
| 录像 | Linux 演示和 CPU 输入复用四宫格 AVI。启用 FFmpeg 封装并使用 NVDEC 时，从四路都带 SPS、PPS 和 IDR 的组开始，直接将压缩数据写入四轨 MPEG-TS。Android 用独立编码 Surface、MediaCodec、MediaMuxer 和 MediaPlayer。 | 已测 Linux AVI 录制、播放和单路放大，以及合成 H.264 的封装、解码、前后定位和四轨时间对齐。板端 H.264 实时封装和 Android MP4 待验。 |
| HMI | [Flutter + Riverpod](../cockpit/lib/main.dart) 实现局部高斯模糊、日夜切换、跟手抽屉、预警胶囊、模拟空调、监看和驻车回放。 | 空调不发送车辆控制指令。内置 A/B 是两组静态采样。演示模式的倒挡和障碍物由用户触发。 |

### 构建

在 Linux x86_64 上验证过的工具链包括 CMake 3.28、Ninja、Clang 和 libc++ 18、Flutter 3.50.3、JDK 21、Android SDK 36、NDK 28.2.13676358。还需 GLM、OpenCV 的 core、imgproc、imgcodecs、videoio、GTK 3、X11、EGL、OpenGL 和 GLES 开发包。重新生成场景需 Qt5 Gui 和 Assimp。FFmpeg 的 libavcodec、libavformat、libavutil、libswscale 开发包用于 H.264。NVDEC 还需 CUDA 驱动及相应开发头文件。

两端统一使用 [Filament 1.68.0](https://github.com/google/filament/releases/tag/v1.68.0)。桌面 SDK 含材质编译器 matc。请把环境变量指向包含 include 和 lib 的目录。Android 后端初始化调用该版本原生 SDK 的 Java VM 入口，升级 SDK 时需重新校验符号与材质版本。

| SDK 包 | 本次校验的 SHA-256 |
| --- | --- |
| `filament-v1.68.0-linux.tgz` | `e171b12e639c4ca3af416069a2dc90d0969d63cc535e6553772a956de4206963` |
| `filament-v1.68.0-android-native.tgz` | `16c6adcade973fc7d374d7db3557e1916e32086f521efc19cbc4569746e464fa` |

在仓库根目录运行以下命令，将示例路径替换为实际的 SDK 和头文件目录。

```bash
export FILAMENT_ROOT=/opt/filament
export FILAMENT_ANDROID=/opt/filament-android
export ANDROID_HOME=/opt/android-sdk
export GLM_INCLUDE_DIR=/usr/include
tools/cockpit/build.sh all
tools/cockpit/build.sh check
```

- [构建脚本](../tools/cockpit/build.sh) 支持 `native`、`linux`、`android`、`all` 和 `check`。脚本启用 `OSV_BUILD_COCKPIT`。在同一构建目录启用 `OSV_BUILD_AVM_SERVICE` 后可一起检查通信服务。
- 允许设置 `OSV_PREPACKED_SCENE` 为同版编译器生成的可信场景绝对路径。已验证在禁用 Qt、Assimp 和 NVDEC 的新构建目录用该方式编译。场景内包含着色器，避免使用未知来源的二进制。
- Linux 启动程序为 `cockpit/build/linux/x64/release/bundle/osv_cockpit`。复制时保留整个 bundle。运行机需提供 GTK、OpenCV、驱动及构建时启用的 FFmpeg、CUDA 等动态库。可用 `OSV_LIBCXX_DIR` 与 `OSV_LLVM_NOTICE` 随包附带 LLVM 运行库及许可说明。
- Android 包为 `cockpit/build/app/outputs/flutter-apk/app-release.apk`。包名 `org.opensurroundview.osv_cockpit`，ARM64，最低 API 24。当前 release 构建使用调试签名，仅供设备测试。已校验 APK 签名、资源、ABI 和 16 KB ZIP 对齐。
- 默认车模为 [小米 YU7](../resources/cockpit/models/xiaomi-yu7/CREDITS.md)，模型采用 CC BY-NC-SA 4.0，仅供非商业使用。运行 `OSV_COCKPIT_MODEL=taycan-turbo-s tools/cockpit/build.sh all` 可改用 [Taycan](../resources/cockpit/models/taycan-turbo-s/CREDITS.md)（CC BY 4.0）。直接使用 CMake 时传入 `-DOSV_COCKPIT_MODEL=xiaomi-yu7` 或 `-DOSV_COCKPIT_MODEL=taycan-turbo-s`，场景编译器按该选项选择模型。
- Linux 和 Android 构建仅打包选中车型的场景与 `CREDITS.md`。预打包场景需将车型选项与原场景匹配，使用外部车模时应随包提供对应署名。显式指定的车辆配置仍优先使用其自带车模。

### 启动和交互

```bash
APP=cockpit/build/linux/x64/release/bundle/osv_cockpit
"$APP"
```

点击主页的「环视」或「智能全景泊车」进入同一分屏。D 挡默认看前方，其他挡位默认看后方。普通环视底栏有三个入口。

- **泊车**。点鸟瞰图上的前、右、后、左切换右窗。点左窗放大鸟瞰，点右窗放大单路。单路内可切换方向、校正、广角和原图。「回到分屏」保留所选方向。
- **3D 环视**。拖动旋转，双指或滚轮缩放，双击复位。主页车模也支持这些手势。
- **车轮**。在画面内切换前轮和后轮，左右分别标明轮位。再次进入时沿用上次选择的车轴。

点击顶部采样胶囊切换 A/B。点击温度打开空调。主页或环视页的「记录仪」提供录制、四路监看和驻车回放。只有车身信号有效、挡位为 P、车速绝对值低于 0.1 km/h 且没有录制或自动切换时才允许回放。

倒挡、障碍物预警、转向辅助按此顺序优先于手动视图。自动切换时关闭抽屉，锁定鸟瞰和对应方向的影像。所有触发信号解除后恢复原视图、方向及 3D 视角。被打断的录像回放会停止并返回主页。可在演示模式的设置中模拟右侧预警，再点「倒挡」「退出倒挡」「退出模拟」检查后视、右视和手动视图的恢复顺序。

#### 左右转辅助

在内置演示中，打开「设置」→「模拟信号」，点「左转」或「右转」。左窗保持车头朝上的鸟瞰，右窗从同侧后方 45° 看向车身和路面。点击底栏另一方向可直接换侧。也可在「后方 3D」和「侧摄像头」之间切换，座舱会在本次会话中记住选择。点「退出模拟」恢复先前的挡位和视图。

Linux 四路回放和板端视频流跟随车身信号。车速低于车型的 `parking.standbySpeedKmh` 时，单侧转向灯触发对应方向，双闪不触发。倒挡或近障预警解除时，仍在生效的转向辅助会重新显示。达到待机车速或车身信号失效时退出转向辅助。

部分仿真轨迹只提供前轮角。[YU7 City Demo 配置](../config/avm-city-yu7.json)在未打灯、D 挡行驶且低于待机车速时，前轮角达到左 5° 或右 5° 即触发。回正至低于 2.5° 后，画面继续更新约 1 秒再退出。反向转角达到 5° 时立即换侧，单侧转向灯优先决定方向。其他车型默认关闭转角触发，详见[车型配置](avm.md#车型与泊车轨迹配置)。

#### 透明底盘

进入 3D 环视、鸟瞰、分屏或前后轮视图，点顶部中间的「透明底盘」。自动切换期间，轨迹线和透明底盘开关移至底部操作栏。首次开启后车身不透明度为 35%，可在设置中调到 0%～100%。调至 100% 或再次点按开关即可关闭。同一会话中再次开启会沿用上次设置的透明效果。

在已观测到的区域，默认车身透明度为 65%，轮胎和轮毂透明度为 45%。把车身不透明度调到 55% 以上时，轮组会随车身一起变实。关闭透明底盘后，车身和轮组均恢复正常显示。

- **内置 A/B 采样**只有静态照片。开启后标注「车身预览」，展示车身和轮组的透明效果。车底盲区没有行驶历史，不报告覆盖率。Android 当前使用此模式。
- **四路行驶回放和实时流**支持在起步前开启。显示「待观测」时车身保持实心，随车辆移动逐步显示此前观测到的路面。覆盖率按车模下部轮廓计算，排除车外的过渡带。无效信号、历史过期、断流或回放重新开始时，旧路面不再显示。历史画面无法反映观测后进入车底的物体。
- **单路、四路监看和行车记录仪**直接展示相机影像，没有透明底盘开关。验证历史融合时使用下文的四路输入和匹配的车身信号。

#### 录像目录

Linux 的 `OSV_RECORD_DIR` 默认为用户数据目录下的 `osv-cockpit/recordings`。Android 使用应用私有目录。录像按约 60 秒分段，H.264 分段还需等待公共关键帧。Linux 的 AVI 和 TS 分开管理空间，各按约 1 GiB 配额回收本应用的旧片段。Android 录制前会检查剩余空间。请为测试指定独立的录像目录。

### 接入四路数据

给实时流和文件回放使用相符的标定、表面映射和车型。以下命令假设输入目录含 `calibration.json`、`surface.bin.z`、`front.avi`、`right.avi`、`back.avi`、`left.avi` 和 `vehicle.csv`。显式传入外部标定时不允许退回演示照片。

```bash
D=build/validation/quad-1080p
N=build/osv-v2/src/runtime
V=config/avm-vehicle.example.json
APP=cockpit/build/linux/x64/release/bundle/osv_cockpit
"$N/osv_pack_cockpit" build/osv-v2/replay.bin "$N/paint.filamat" \
    "$D/surface.bin.z" "$D/calibration.json" "$V"
OSV_SCENE=build/osv-v2/replay.bin OSV_VEHICLE_CONFIG="$V" OSV_REPLAY_DIR="$D" "$APP"
```

连接板端时只设置 `OSV_BOARD_STREAM`，不同时指定回放目录。先按 [AVM 部署指南](avm.md#构建和启动算法服务)配置输入和 SSH 隧道。通过隔离网络直连时，将 `BOARD_IP` 设为板端的 IPv4 地址。

```bash
OSV_SCENE=build/osv-v2/replay.bin OSV_VEHICLE_CONFIG="$V" \
    OSV_BOARD_STREAM="${BOARD_IP:-127.0.0.1}:7447" OSV_VIDEO_DECODER=auto "$APP"
```

`auto` 在设备支持时尝试硬解，遇到硬件错误重连并回退 CPU。`nvdec` 要求硬解，`cpu` 显式使用软件。NVDEC 显示路径仍有显存内上传。CPU 回放有颜色转换与纹理上传。主显示链路不经 Dart 传递相机像素。只有离屏图像测试主动读回像素。

### 回归与实测

```bash
cmake -S . -B build/osv-v2 -DOSV_BUILD_COCKPIT=ON -DOSV_BUILD_AVM_SERVICE=ON
cmake --build build/osv-v2 --parallel 8
ctest --test-dir build/osv-v2 --output-on-failure
OSV_TEST_EGL=1 OSV_STRESS_SECONDS=120 \
    build/osv-v2/src/runtime/osv_cockpit_test build/osv-v2/scene.bin
```

[视频流测试](../tests/avm/board_stream_test.py)在回环地址启动算法服务，验证四路回放和视频传输。测试座舱断流恢复时，另行检查断流后信号与历史失效、重连后画面恢复。GL 测试需要支持 GL 的 X11 显示环境。没有显示时会跳过，不能据此认定通过。

| 验证项 | 实测结果 |
| --- | --- |
| CTest | 已通过 GLX、EGL、车漆切换、轮视图取景、泊车抢占、底盘掩码、四轨 AVC、算法和传输回归。测试项随构建选项和驱动变化。 |
| Flutter | 静态分析无问题，20 项测试通过，覆盖短拖动、状态更新、1280×720、890×400、640×320、左右转切换、倒挡抢占和驻车限制 |
| 桌面交互 | 1280×720 独立 Xvfb 会话使用 Mesa llvmpipe 和 Flutter Impeller。已操作展厅、环视、鸟瞰、空调、录制、回放与单路选择，并正常关窗 |
| 四路输入 | 1920×1080 文件回放通过。本机服务以四路 1080p 输入和 640×360 算法分辨率运行，软件 JPEG 通信、失联和重连通过 |

### 安卓画质与交互

- Android 场景纹理以 1920 × 1080 的像素量为参考，超宽屏可将长边提高到 2160 像素，短边按比例取整。EGL 优先请求至少 2 个采样点的可录制窗口，设备不支持时沿用普通配置。日志中的 `OSV: Scene surface` 会记录实际尺寸和采样数。
- 展厅和 3D 环视的拖动阈值为 6 个逻辑像素，按钮沿用系统设置。只改变相机角度时，纹理独立更新，避免重建仪表与菜单。
- 前轮和后轮视图分别标明左右轮位。每侧相机对准对应轮心，采用接近俯视的角度，从竖直方向向车外偏转 9°，车头朝上，外侧保留路面。常规横屏下，画面纵向从约 3.5 个轮胎直径过渡到 3 个。车模缺少独立轮组时，打包工具按车型配置的前后轴位置、车宽和轮胎半径估算取景中心。
- 安卓渲染线程在绘制后按本帧开始时间加 15 ms 安排下一次检查。若刚错过手势更新，仅在末次绘制后的 48 ms 内以 2 ms 间隔复查，空闲时恢复 16 ms 间隔。场景无变化时跳过绘制。
- 更新内置车漆着色器时需重新打包 `scene.bin`。使用旧版 `OSV_PREPACKED_SCENE` 不会自动得到新着色器。

验证 Android 交互时，分别记录展厅和 3D 环视的连续旋转帧率、完整手势帧率和慢拖首帧时间。使用 SurfaceFlinger 的图层呈现记录核对实际显示节奏。模拟按下到首次新画面的时间包含手势阈值等待，无法据此推算真实触控延迟。

### 待验证项目

1. 在 Android 真机上继续核验双指缩放、编码、回放、后台清理与重新创建 Surface。
2. Android 如要接收板端四路实时视频，还需接入订阅协议、硬件解码、分组同步和断流策略。当前 MediaCodec 用于录像编码。
3. 使用相同标定、车型和图层复测四路输出。联调板端服务和 Isaac Sim，按相同起止时点测量冷启动、延迟分位数、GPU 回读和丢组。重点验证持续硬解时的录制与恢复。
4. 在目标设备上完成两小时以上压力测试，包括断流、重连、录像切段、资源占用和重复前后台。可把 `OSV_STRESS_SECONDS` 设为 7200 做桌面离屏专项测试。该专项无法覆盖整机验收。
