# 四摄像头环视

`osv-avm` 把前、右、后、左四路鱼眼图像与同一时刻的车辆信号合成到 1280×720 的车机画面。Linux 桌面应用、无窗口回放和车载设备输入共用一套处理流程。

## 环视核心与车端接入

地面选源、近车几何估高、投影缓存和历史有效期的配置及复测方法见[地面融合与回放验证](ground_scene.md)。

`osv_avm_core` 处理标定投影、拼接、运动补偿、泊车轨迹和辅助检测。构建时只请求 GLM 和 OpenCV 的 `core`、`imgproc`。车端采集适配器负责相机同步和 CAN 信号归一化，NV12 可原样进入算法接口。独立的 `osv-isaac-hil` 通过 `osv_isaac_bridge` 解析 Isaac Sim 的 `OSVLIVE1` 数据。回放、V4L2 和 SocketCAN 走独立的 `osv_avm_io`。

外部项目只需复制 [`src/core/`](../src/core/) 并链接 `osv_avm_core`。以下示例假定复制后的目录为 `third_party/avm_core`，业务目标为 `vehicle_app`。头文件目录由 CMake 目标传递，旧版本调用方需将包含路径更新为 `avm/Processor.h` 等，几何头文件使用 `avm/geometry/`。

```cmake
add_subdirectory(third_party/avm_core)
target_link_libraries(vehicle_app PRIVATE osv_avm_core)
```

每个采集会话创建一个 [`avm::Processor`](../src/core/include/avm/Processor.h)。初始化时传入 `CoreConfig`，每组曝光只调用一次 `process` 或 `processForDisplay`。标定解析、信号解码、图像同步、渲染和录像由调用方或适配器完成。

```cpp
#include "avm/Processor.h"

// rig 和 geometry 由车型适配器提供
avm::CoreConfig config;
config.cameras = rig;
config.vehicle = geometry;
config.maxSignalAgeSeconds = .5;
avm::Processor processor(config);

// 每次循环传入一组曝光。采样时间与曝光时间使用同一时钟，单位为秒。
avm::ImageSet images{{}, exposureSeconds, frameId};
for (int i = 0; i < 4; ++i) {
    // y、uv 是已同步的四路平面视图。外部设备内存可用 owner 保活。
    images.nv12[i].y = y[i];
    images.nv12[i].uv = uv[i];
}
avm::VehicleSignals input;
input.gear = {avm::Gear::Drive, gearSeconds};
input.speedKmh = {4.5f, speedSeconds};
input.frontWheelDeg = {12.f, steeringSeconds};
input.indicator = {avm::Indicator::Left, indicatorSeconds};
input.sonarM = {{.8f, sonarSeconds}, {1.2f, sonarSeconds}};
const avm::FrameResult result = processor.process(images, input);
const cv::Mat &bird = result.bird;
const auto &track = result.track(avm::Guides::Dynamic);
```

- `ImageSet.nv12` 按前、右、后、左存放四路 8 位 NV12，本实现使用 BT.601 有限范围。Y 为 H 行 W 列的 `CV_8UC1`，UV 为 H/2 行 W/2 列的 `CV_8UC2`，每个元素先 U 后 V。宽高必须为偶数，两平面的行步长可不同。若 Y 和 UV 前后相连且行步长相同，可用 `avm::Nv12Image::fromPacked(rows)` 传入高度为 3H/2 的单通道矩阵。使用外部地址时维持其生命周期，或在 `owner` 保存共享所有者。
- 也可填入 `ImageSet.bgr` 的四张非空 `CV_8UC3` 图像。同一组内只填一种格式。每路宽高比须匹配各自的标定。曝光时间必须有限、非负、严格递增。图像或时间被拒绝时，历史状态保持原值。`frameId` 由调用方指定并随结果返回。
- 每个信号有独立的采样时间和有效位。默认构造表示未收到，赋值 `{值, 时间}` 表示有效。挡位、车速、前轮角任何一项缺失、越界或过期，核心继续输出鸟瞰，清除车底运动历史、轨迹和车身联动预警。转向灯、按键、各路超声波和两侧盲区信号分别过期。未来的采样不参与当前帧。
- `FrameResult` 提供 `bird`、`coverage`、`terrain`、`terrainKnown`、`gains`、`wheelAngleRad`、`vehicle`、`alerts`、`parking` 和轨迹点。`parking` 包含自动视图、触发变化、按键上升沿、最近距离和地面线段。界面切换静态、动态和关闭轨迹时可复用同一帧。单路校正、3D 纹理图和局部车底细节可按需通过 `panorama()` 和 `terrainPatch()` 读取。
- 图像结果是可复用缓冲区的只读视图。读取该组输出期间保留输入图像内容，跨 `process()` 或 `reset()` 保存结果时对所需的 `cv::Mat` 调用 `clone()`。回放跳转或重新连接前调用 `reset()`。更换车型或标定时新建处理器。

下列命令构建无窗口的 `osv-avm`，保留录像回放、V4L2 和 SocketCAN，关闭合成输入。

```sh
cmake -S . -B build/vehicle -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=OFF -DOSV_BUILD_AVM=ON -DOSV_AVM_DEMO=OFF
cmake --build build/vehicle --parallel
```

[Flutter 座舱](cockpit-v2.md)由 `tools/cockpit/build.sh` 启用 `OSV_BUILD_COCKPIT` 构建。[Isaac 发送端](../simulation/isaac/bridge/)通过 `OSV_BUILD_ISAAC_BRIDGE` 单独启用。

更换车型时先按[车型配置与投影缓存](vehicle_profiles.md)检查几何、网格、四路相机内外参和 CAN 信号表。相机标定与车型几何共用车身坐标原点。启用 `OSV_BUILD_AVM_TOOLS` 构建 `osv_export_bowl`，为座舱生成同一套标定与车型的 GPU 映射。

内置 Tokyo Street 标定和采集图位于 `demos/cockpit/captures/tokyo-street/`，配套映射位于 `demos/cockpit/surface_maps/`。外部采集目录沿用 `calibration.json` 和 `position-*` 命名。

```sh
python3 -m tools.avm.prepare_surface <采集目录> <osv_export_bowl路径> <surface.bin.z> --vehicle-config <车型JSON>
```

## 板端算法服务与车机渲染

根据相机接线位置选择一种会话。四路顺序均为前、右、后、左。核心只处理图像、配置和车身信号，采集、编码、传输和渲染在核心外实现。

- [相机接入板端](#板端直采与同步视频)时，服务启动时指定四路 `--input` 或 `--replay`。Linux 座舱用 `OSV_BOARD_STREAM` 订阅视频和同帧算法结果。
- [实时硬件在环](#isaac-sim-实时硬件在环)时，仿真发送端将四路图像和车身信号送给板端。座舱沿用同一订阅接口。
- [跨设备分析基准](#跨设备回放基准)中，服务端省略输入源。`osv-avm-benchmark` 用 `--avm-service` 发送分析图和车身信号，测量算法与传输开销。服务端为每次连接校验相机和车型配置，按帧号和曝光时间回传结构化结果及请求的图层。

核心的 [`processForDisplay`](../src/core/include/avm/Processor.h) 每次推进一帧，返回 [`RenderFrame`](../src/core/include/avm/FrameState.h)。调用者在同一次曝光中选择 `process` 或 `processForDisplay` 之一。`RenderLayers{false, false}` 只返回结构化结果，车底历史仍持续更新。`pose` 是本段连续车身信号的航位推算，X 向前、Y 向左，位置单位为米，航向单位为弧度。信号失效时 `pose.valid` 为假，重新有效、相邻曝光间隔超过 0.5 秒或会话重建时从原点开始。

### 构建和启动算法服务

以下命令在安装了 CANN、mxVision、GLM 和 CMake 的板端运行。可通过 `-Dglm_DIR=/path/to/share/cmake/glm` 指定 GLM。使用系统 OpenCV 时关闭 `OSV_USE_MXVISION_OPENCV`。服务需要 OpenCV 的 core、imgproc、imgcodecs 和 videoio，板端无需 Qt、SDL 或 Isaac Sim。

```sh
export LD_LIBRARY_PATH="/usr/local/Ascend/cann/lib64:/usr/local/Ascend/mxVision/opensource/lib:/usr/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cmake -S . -B build/avm-board -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_SHARED_LIBS=ON -DBUILD_TESTING=OFF \
  -DOSV_BUILD_AVM_SERVICE=ON -DOSV_BUILD_ASCEND=ON -DOSV_USE_MXVISION_OPENCV=ON
cmake --build build/avm-board --target avm_service --parallel 2
cmake --install build/avm-board --prefix "$PWD/build/avm-board/dist" --component avm_service
OSV_AVM_BACKEND=ascend build/avm-board/dist/bin/avm_service --listen 127.0.0.1:7447
```

部署时一起复制 `bin/avm_service` 和 `lib/libavm_core.so`，保留相对目录。目标设备需提供匹配的 CANN 和 OpenCV。服务默认只监听本机回环地址，每次服务一个连接。加 `--once` 可在首个会话结束后退出并查看 DVPP 统计。跨设备调试时在车机另开终端，将 `user@board` 替换为板端账号和主机名。端口 7447 用于视频和结果，7448 仅供硬件在环的传感器上行使用。

```sh
ssh -N -L 127.0.0.1:7447:127.0.0.1:7447 -L 127.0.0.1:7448:127.0.0.1:7448 user@board
```

[传输协议](../src/adapters/transport/) 使用带版本和长度校验的 TCP 消息，单次输入上限 32 MiB，结果上限 4 MiB。协议本身没有认证或加密，仅在隔离的可信网络或受保护的隧道内使用。车机和板端需使用相同协议版本。

### 构建和启动车机

先按[座舱构建指南](cockpit-v2.md#构建)配置 Linux 工具链。接收 H.264 需要在车机端配置 CMake 前安装 `pkg-config`、`libavcodec-dev`、`libavutil-dev` 和 `libswscale-dev`，缺少时仅支持 JPEG。车机无需安装 CANN。NVIDIA 车机还需 CUDA Toolkit 的头文件与驱动开发库、支持 CUDA 硬解的 FFmpeg 和提供 NVDEC、CUDA/OpenGL 互操作的 NVIDIA 驱动。配置成功会打印 `Board-stream client supports NVDEC`。找不到开发依赖时只编译可用的解码路径。带 CUDA 的车机包运行时依赖 `libcuda.so.1`，没有 NVIDIA 驱动的目标机请用 `-DOSV_ENABLE_NVDEC=OFF` 单独构建。

从仓库根目录构建 Linux 座舱，并用与板端一致的标定、映射和车型打包场景。

```sh
tools/cockpit/build.sh linux
N=build/osv-v2/src/runtime
"$N/osv_pack_cockpit" build/osv-v2/vehicle.bin "$N/paint.filamat" \
  surface.bin.z calibration.json vehicle.json
```

接入板端见下一节。本机 AVI 回放使用 [`OSV_REPLAY_DIR`](cockpit-v2.md#接入四路数据)。若只需测量算法和传输，可以单独构建无窗口的基准工具。

```sh
cmake -S . -B build/benchmark -DCMAKE_BUILD_TYPE=Release -DOSV_BUILD_AVM_BENCHMARK=ON
cmake --build build/benchmark --parallel
cmake --install build/benchmark --prefix "$PWD/build/benchmark/dist" --component avm_benchmark
```

### 板端直采与同步视频

两端使用相同的相机标定和车型几何。下列直采、回放和仿真示例默认通过[上面的 SSH 隧道](#构建和启动算法服务)通信。使用隔离的可信网络直连时，在两端分别将 `BOARD_IP` 设为板端接口的 IPv4 地址。请按前、右、后、左的顺序替换相机设备路径，并指定实际配置文件。

```sh
# 板端
OSV_AVM_BACKEND=ascend build/avm-board/dist/bin/avm_service \
  --listen "${BOARD_IP:-127.0.0.1}:7447" --input-format nv12 --fps 30 --bitrate-kbps 4000 \
  --capture-memory auto \
  --input /dev/video0 --input /dev/video1 --input /dev/video2 --input /dev/video3 \
  --vehicle-config vehicle.json --calibration calibration.json --can can0 --can-map can.json

# NVIDIA 车机侧，强制验证硬解
OSV_SCENE=build/osv-v2/vehicle.bin OSV_VEHICLE_CONFIG=vehicle.json \
  OSV_BOARD_STREAM="${BOARD_IP:-127.0.0.1}:7447" OSV_VIDEO_DECODER=nvdec \
  cockpit/build/linux/x64/release/bundle/osv_cockpit
```

相机应输出 V4L2 单平面逐行 NV12，8 位、BT.601 有限范围，匹配标定尺寸和帧率。NV12M、多平面接口或厂商私有缓冲需另接采集适配器。没有 CAN 时可同时省略 `--can` 和 `--can-map`，依赖信号的功能按有效性降级。没有驱动时间戳时按到达时间估算。30 FPS 下，采集线程会重新读取时间落后超过约 16.7 ms 的相机，传感器仍需硬件同步。

| 阶段 | 数据和同步 |
| --- | --- |
| 初始化 | [板端服务](../src/app/avm_service/BoardStream.cpp)校验订阅参数，车机核对标定和车型几何。硬解会话先用独立编码器发送四个中性 IDR，预热 NVDEC、纹理及离屏着色器。车机确认后才开启采集。预热画面不显示，正式视频以新的 GOP 开始。 |
| 采集 | [V4L2](../src/adapters/avm/Nv12Capture.cpp) 默认尝试 `--capture-memory auto`。如果四路都接受页对齐的 DVPP USERPTR 缓冲且步长为 64 字节的倍数，[VPC 与 VENC](../src/backends/ascend/AscendCodec.cpp) 直接共用采集地址，两者读取结束后归还驱动。初始化不兼容时四路一起回退 MMAP。`userptr` 强制直采，失败时报错。`mmap` 和文件回放每组并行导入一次 DVPP 内存。 |
| 并行处理 | VENC 按原始分辨率硬编 H.264 Main，每路默认 CBR 4000 kbit/s，一秒 GOP，无 B 帧。VPC 转色、缩放和批量投影，核心按曝光顺序处理。`--processing-width` 只改变算法分辨率。未请求车底图时，[核心](../src/core/algorithm/pipeline/Processor.cpp)先发布当前预警、位姿、轨迹等结果，再更新车底历史。需要车底时先更新再发布，避免画面落后一帧。 |
| 传输 | 实时采集仅保留一组待处理画面，拥塞时在编码前替换并记录 `dropped_before_encode`，回放保留所有组。板端校验编码 PTS，通过同一 TCP 连接发送组头、逐路视频和同帧结果。硬解路径按路发送，不等四路全部完成。[接收端](../src/adapters/transport/BoardClient.cpp)直接收进带填充的 FFmpeg 压缩包缓冲，边收边解。已编码的参考帧不可跳过。 |
| 显示 | 校验帧号、相机编号、曝光时间、分辨率和请求图层后才显示。NVDEC 输出显存中的 NV12，保留解码帧引用，在生产者 CUDA 流上写入[共享 OpenGL 纹理](../src/rendering/avm/Nv12Textures.cpp)。鸟瞰、3D、原始鱼眼、[单路和广角校正](../src/rendering/avm/Scene.cpp)共用同一对四层 Y、UV 纹理，在着色器中完成 BT.601 转色。 |

**如何判断走了哪条路径**

- 板端日志的 `memory=DVPP-USERPTR` 和 `userptr_frames` 表示采集直接写进 DVPP。`direct_nv12` 只表示 VPC 直接读取共享输入，也包含已导入的 MMAP 回放。`codec=H264` 表示四路 VENC，`--software-codec` 仅用于 JPEG 兼容测试。
- Linux 座舱默认使用 `OSV_VIDEO_DECODER=auto`。可用 `nvdec` 强制 NVIDIA 硬解，或用 `cpu` 选择 FFmpeg 软件解码。
- NVDEC 输出与 OpenGL 互操作时保留解码帧引用，等待显存内复制结束。启用 FFmpeg 封装后可直接将配对的四路 H.264 码流录入 MPEG-TS，详见[录像目录](cockpit-v2.md#录像目录)。
- [输入线程](../src/runtime/LinuxSource.cpp)在连续 500 ms 无更新时清除旧画面和告警。连接异常后重建会话和历史，恢复前保持信号不可用。

#### 板端回放与延迟复测

板端回放目录需四个等长 NV12 文件、`vehicle.csv` 和 `calibration.json`，车机只需相同标定与匹配的 `surface.bin.z`。示例按样例包的 90 组循环 10 次。每轮运行一个客户端，`--once` 模式下下一轮需重启服务。

```sh
# 板端按 30 FPS 回放，测试吞吐上限可另加 --unpaced
OSV_AVM_BACKEND=ascend build/avm-board/dist/bin/avm_service --listen "${BOARD_IP:-127.0.0.1}:7447" \
  --once --replay /path/to/nv12 --input-format nv12 --fps 30 --repeat 10

# 测量接收、解码和结果就绪。加 --all-layers 可同时请求轮毂、车底及掩码
build/benchmark/osv-avm-benchmark /path/to/maps --board-stream "${BOARD_IP:-127.0.0.1}:7447" --video-decoder nvdec
```

复测时分别记录首组和稳态延迟。基准工具的 `capture_to_decoded_result` 从板端开始读文件算到车机完成解码及同帧结果校验，不含显示换帧、真实相机曝光和读出。跨设备计时受时钟漂移和链路不对称影响。文件回放无法验证 V4L2 驱动的 USERPTR 支持和相机同步，需在目标设备上另测。

### Isaac Sim 实时硬件在环

本机同时运行 Isaac Sim、独立的 [HIL 发送端](../simulation/isaac/bridge/SensorSender.cpp) 和 Linux Flutter 座舱。板端运行同一个 `avm_service`。相机源可选 `--sensor-listen`、`--replay` 或四个 `--input`，三者互斥。仅第一种需要仿真发送端。

1. Isaac Sim 等待前、右、后、左四个鱼眼渲染结果的参考时间一致，根据相机实际渲染的外参反算车姿，检查四路车姿偏差。每组携带帧号、相对曝光时间、本机单调时钟、挡位、速度、前轮转角、转向灯及距离信号。使用与车辆和场景匹配的标定与采样贴图。
2. 连接远端服务时默认使用 `--uplink nvenc`，在 GPU 上把 RGB 转成 BT.601 有限范围 NV12。Warp 与 FFmpeg NVENC 通过三个带读写锁和序号校验的 CUDA IPC 缓冲区共享数据。目录中只发布描述符和信号。四个独立低延迟 H.264 编码器关闭 B 帧。信号和带帧号、相机编号的四个访问单元经同一 TCP 连接上传。
3. [板端传感器入口](../src/app/avm_service/SensorInput.cpp) 校验标定、车辆几何、帧率与各路编号。四个 [DVPP VDEC 通道](../src/backends/ascend/AscendVideoDecoder.cpp) 直接写入 NV12 缓冲区。处理和编码共享该组输入，VPC、环视算法和四路 VENC 并行工作。板端返回接收确认后，发送端取最新一组曝光，避免网络变慢时积压原始图像。已编码的参考帧按序解码，只允许在下一次编码之前丢弃过期的整组输入。
4. 模拟车机只连接板端视频端口。NVDEC 将四路回传视频解码为 GPU 表面，按相同帧号和曝光时间匹配算法结果，通过 CUDA/OpenGL 互操作渲染。允许 GPU 内部搬运和压缩码流的网络复制。核心算法和生产车机包均无需 Isaac Sim。

#### 启动和复测

先按本章的车机构建步骤生成 Linux 座舱和场景编译器。硬件在环还需板端 `avm_service`、本机 Isaac Sim、Qt5 Core、支持 NVENC 和 NVDEC 的 FFmpeg、CUDA 开发文件及 NVIDIA 驱动。

```sh
# 在仓库根目录构建仿真发送端、本机服务和映射工具
cmake -S . -B build/hil -DCMAKE_BUILD_TYPE=Release \
  -DOSV_BUILD_ISAAC_BRIDGE=ON -DOSV_BUILD_AVM_SERVICE=ON -DOSV_BUILD_AVM_TOOLS=ON
cmake --build build/hil --parallel

# 四路 1920×1080 标定和车机映射，需 Python、NumPy 和 OpenCV
mkdir -p build/avm-hil-maps
cp simulation/isaac/quad-1080p/calibration.json build/avm-hil-maps/
python3 -m tools.avm.prepare_surface build/avm-hil-maps build/hil/osv_export_bowl \
  build/avm-hil-maps/surface.bin.z --ideal-lens
```

将同一份 `calibration.json` 和板端的 `bin`、`lib` 目录放在部署目录中。请先配置[双端口 SSH 隧道](#构建和启动算法服务)，或在隔离网络中为两端设置 `BOARD_IP`。下例的 `--once` 适合单次测试。循环仿真请去掉 `--once`，让服务在会话断开后继续接受连接。

```sh
# 在板端部署目录中运行
export LD_LIBRARY_PATH="/usr/local/Ascend/cann/lib64:/usr/local/Ascend/mxVision/opensource/lib:/usr/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
OSV_AVM_BACKEND=ascend ./bin/avm_service --once --fps 30 --bitrate-kbps 4000 \
  --listen "${BOARD_IP:-127.0.0.1}:7447" --sensor-listen "${BOARD_IP:-127.0.0.1}:7448" --calibration calibration.json
```

```sh
# 本机仓库根目录。启动器等待四路相机就绪，再连接发送端和独立车机
python3 tools/isaac_sim/run_tokyo_cockpit.py --scenario corner --aa performance \
  --hil-host "${BOARD_IP:-127.0.0.1}" --hil-maps build/avm-hil-maps --fps 30 \
  --uplink nvenc --bitrate-kbps 4000 --video-decoder nvdec --hil-frames 900
```

- `--hil-frames 900` 表示发送 900 组后结束，计数来自发送端。省略此项可持续交互。自定义端口用 `--board-port` 和 `--sensor-port`。自定义车型时板端和启动器传入匹配的 `--vehicle-config`。
- `--uplink nvenc-host` 从主机内存的 RGB 转 NV12 后调用 NVENC，可诊断 CUDA IPC 环境。`--uplink nv12` 直接上传紧密排列的原始 NV12，跳过上行编解码。四路 1080p、30 FPS 仅像素就需 2.986 Gbit/s，远端模式默认用有损 H.264 降低带宽需求。对需要逐像素验证的算法可使用高速链路传原图或使用板端 `--replay`。
- 省略 `--hil-host` 可在本机启动 CPU 服务，使用 NV12 上行和 JPEG 回传。可通过 `--service`、`--sender`、`--cockpit` 和 `--native-dir` 指定程序及编译器目录。启动器按标定原始尺寸采集，并在临时目录打包本次会话的场景。

#### 低延迟选项

四路输入、传输码流和车机解码可以保持 1920×1080，板端分析使用单独的分辨率。以下选项可独立启用。

| 位置 | 参数 | 行为和限制 |
| --- | --- | --- |
| 板端 | `--processing-width 768` | VPC 按标定缩放到 768×432 做分析，车机继续使用原尺寸视频。小目标、拼接边缘和底盘纹理需要另行评估。省略时使用原始分析尺寸。 |
| 板端 | `--relay-avc` | 仅用于 `--sensor-listen`、Ascend 硬解和独立四路 H.264 包。四路提交 VDEC 后，直接转发同一组码流。车机与板端并行硬解。板端仍对每组执行 VPC 和算法，车机等待结果并校验帧号和曝光时间。原始 NV12、V4L2、回放继续由板端 VENC 编码，不使用此选项。 |
| 板端 | `--prior-terrain` | 用当前车身信号和当前位姿读取此前已观测的地面，发布后写入本组新观测。与转发模式合用时，采集线程在提交四路解码后继续收取 VDEC 结果并执行 VPC，发送线程可并行回传码流、投影底盘和压缩 JPEG。断流、失效信号和场景回绕会清除历史。首组及未观测范围保持未知。 |
| 板端 | `--replay-cache-mib 768` | 仅对短 NV12 回放启用。按原始帧总字节数核对上限，整段预载进 DVPP 后按帧借用，日志打印耗时和字节数。每路宽度需满足 64 字节步长对齐。另需预留设备分配对齐和运行时内存。默认保留 mmap 回放。 |
| Isaac Sim | `--aa realtime` | City Demo 保留两次光线反弹和直接照明，关闭部分光照缓存，启动时校验四路首帧道路区域亮度。CUDA 模式下借用 RGBA 缓冲区，NV12 转换完成后才推进 Kit。 |

若使用近车高精度地面历史，且本组只需要此前的地面观测或不显示底盘，算法会先更新四路亮度增益。未请求车轮视图和地面决策、相机与车身信号有效且当前车速和挡位均不触发图像告警时，鸟瞰合成及下一帧的运动检测参考图挪到回传后完成。订阅地面决策的客户端会在回传前取得同帧选源和停车时长。低速移动物体检测和车道偏离检测仍用本帧图像，下一组开始前完成本组历史更新。

AVC 转发保留编码参考帧顺序。任何一组解码失败都会结束本次会话。解码图像与算法结果按曝光成组后才能显示。板端批量硬件重映射可以返回借用的 ROI，融合器在下次调用后端前读完，不向外暴露其地址。

测量硬件在环延迟时，从仿真端取齐四路图像开始计时。文件回放从板端读取本组数据开始计时，预载在开流前完成。两者都以车机实际换帧为终点，不含屏幕扫描。首组单列，稳态统计 P95、P99、超过 33 ms 的组数、源跳组、板端丢组和实际换帧数。

#### NVIDIA City Demo 交通场景

`--scenario city` 使用本地 `build/isaac-city-traffic/final/CityDemo-YU7-Traffic.usdz` 和 `config/avm-city-yu7.json`，也可以通过 `--scene` 指定带 `nvidiaCityDemoTraffic` 标记的场景。`--scene-start` 以秒为单位。启动时先让 RTX 初始化四路相机，再把车辆、交通和行人定位到指定时刻。仿真从 USD 车辆轨迹读取速度、转角和转向灯，根据实际渲染的相机位置匹配信号。场景未提供超声波或盲区距离，这些字段填 `-1`。

场景包和座舱共用一套小米 YU7 网格。实时采集时，Isaac Sim 只在当前会话隐藏自车外壳，座舱单独绘制车身与轮组。这可以避免自车阴影进入历史地面。直接查看 USDZ 时仍能看到 YU7。

**保留完整视野的实时仿真**沿用原场景的虚拟相机外参和车辆尺寸。YU7 网格按这套尺寸适配，实车需独立标定。按像素中心分别缩放横纵内参，让 RTX 以 1920×1080 直接采样原 640×480 鱼眼相机的完整视野。此方法仅适用于可以重新渲染的仿真相机。实车和已有录像需使用与原始输入匹配的标定。

`--panorama` 保留车周地面的几何投影，将碗面外圈的视线延长到路面或半径 30 m 的公共圆柱上。这个半径是远景假设，没有测量物体深度。靠近车辆的行人和车身仍可能倾斜或出现重影。导出器按相机上方的有效视野选择碗面高度，覆盖不足时回退到原有曲面。映射在离线生成，车机运行时继续使用同一格式的 GPU 查找表。

在仓库根目录执行下列命令。沿用前面 `build/hil` 中的映射工具，生成标定时使用新目录，以免覆盖既有标定。

```sh
M="$PWD/config/avm-city-yu7.json"
V="$PWD/build/avm-city-views"
F="$V/full-fov-new"
S="$PWD/build/isaac-city-traffic/final/CityDemo-YU7-Traffic.usdz"
# 首次生成时，从原始交通场景读取标定。已有 YU7 包时也可直接用它读取标定。
SRC="$PWD/build/isaac-city-traffic/source/CityDemo-ModelY-Traffic.usdz"
if test -f "$S"; then SRC="$S"; fi
python3 tools/isaac_sim/prepare_hil_calibration.py "$SRC" "$F/calibration.json"
python3 -m tools.avm.prepare_surface "$F" build/hil/osv_export_bowl "$F/surface.bin.z" \
  --vehicle-config "$M" --ideal-lens --panorama
# 仅首次生成需要带有 pxr 和 numpy 的 Python 环境，脚本保留原包和模型署名。
if ! test -f "$S"; then
  R="$PWD/build/osv-v2/src/runtime"
  "$R/osv_pack_cockpit" "$F/scene.bin" "$R/paint.filamat" "$F/surface.bin.z" "$F/calibration.json" "$M"
  python3 tools/isaac_sim/prepare_yu7_city.py "$SRC" "$F/scene.bin" --output "$S"
fi
```

按上节启动板端服务时，传入新生成的 `calibration.json` 和对应车型配置。发送端和车机共用这份标定。当前循环演示在两端使用 `$M` 把待机阈值调至 40 km/h，以便在场景行驶中观察环视。该设置仅供仿真使用。

```sh
python3 tools/isaac_sim/run_tokyo_cockpit.py --scenario city --scene "$S" --loop \
  --hil-host "${BOARD_IP:-127.0.0.1}" --hil-maps "$F" --vehicle-config "$M" \
  --fps 30 --aa performance --uplink nvenc --bitrate-kbps 4000 \
  --video-decoder nvdec
```

要复现连续左右转，给上面的命令加上 `--scene-start 52`。这段轨迹没有打转向灯，座舱根据[前轮转角](cockpit-v2.md#左右转辅助)在场景约 53.4 秒显示左后方，55 秒切到右后方，约 56.3 秒恢复原视图。

**历史重构对照测试**使用另一套 1920×1080 内参，将 USDZ 内的 640×480 标定按像素中心等比例放大 3 倍并从上下各裁 180 像素。以下命令复现这套配置。对已有的裁切录像也可以用原标定和新版 `--panorama` 单独生成映射，不能直接混用两套标定和映射。

```sh
# 本机仓库根目录，已准备好配套的标定、车型和映射文件
D="$PWD/build/avm-city-ab"
S="$PWD/build/isaac-city-traffic/final/CityDemo-YU7-Traffic.usdz"
# 板端按上节启动传感器输入和视频服务，指定配套的 --vehicle-config 和 --calibration
python3 tools/isaac_sim/run_tokyo_cockpit.py --scenario city --scene "$S" --scene-start 23 \
  --hil-host "${BOARD_IP:-127.0.0.1}" --hil-maps "$D/maps" --vehicle-config "$PWD/config/avm-city-yu7.json" \
  --fps 30 --aa performance --uplink nvenc --bitrate-kbps 4000 \
  --video-decoder nvdec --hil-frames 900
```

交互式循环运行时将上面的 `--hil-frames 900` 替换为 `--loop`。首次从 `--scene-start` 指定的位置开始，之后每轮从场景零秒开始。省略 `--scene-start` 可让第一轮也从头播放。每次回到起点时，启动器记录 `CITY_LOOP`，帧号、曝光时间和板端连接保持连续。随每组图像发送的场景编号 `epoch` 会递增。板端以实际消费组的编号为准，清空位姿、车底、告警、在线标定及泊车历史。这样即使跨圈首组被更新的输入替换，下一组仍能触发重置。板端文件回放的 `--repeat` 同样按圈重置。

循环模式下，发送端异常退出时启动器保留 Isaac Sim 和车机，等待 0.5 至 5 秒后重启发送端，用新的编码参考帧恢复。关闭模拟车机窗口即可结束本机仿真，常驻板端服务将继续等待连接。

固定步长采集单独运行。每组同时写出 `front.nv12`、`right.nv12`、`back.nv12`、`left.nv12` 和一行 `vehicle.csv`。写文件时去掉 CUDA 行填充，采集速度不计入实测帧率。指定新输出目录以避免覆盖已有素材。

```sh
producer="$PWD/tools/isaac_sim/tokyo_live.py"
profile="$PWD/config/avm-city-yu7.json"
scratch=$(mktemp -d)
(
  cd "$scratch" || exit 1
  "$HOME/isaacsim/6.2.0/python.sh" --no-ros-env "$producer" "$S" "$scratch" \
    --scenario city --scene-start 42.5 --frames 60 --fps 30 --aa performance \
    --cuda-frames --sensor-calibration "$D/maps/calibration.json" \
    --vehicle-config "$profile" --record-nv12 "$D/replay-new"
)
```

把采集目录复制到板端。按[板端回放与延迟复测](#板端回放与延迟复测)使用 `--replay /path/to/replay-new --input-format nv12 --fps 30 --repeat 15`，显式传入 `--calibration` 和 `--vehicle-config`。用相同的标定、映射和车型打包场景，按[直采示例](#板端直采与同步视频)设置座舱环境变量。板端数据、实时仿真和采集工具分别独立运行。

### 四路 NV12 输入

本节说明车机采集后送给板端的方式。在 `osv-avm` 和 `osv-avm-benchmark` 中显式指定 `--input-format nv12`。`--fps` 指定原始文件的曝光时钟或相机请求帧率，默认 30。基准程序的发送节拍由 `--target-fps` 控制。请同时更新两端的程序和动态库，`ImageSet` 的布局已经变化。

- Linux 采集使用单平面接口 `V4L2_PIX_FMT_NV12`，要求逐行扫描，宽高与各自的标定一致。采集线程读驱动返回的 `bytesperline`，用内存映射借用帧，等最后一个使用者释放后才重新排队。驱动明确报告全范围或不兼容色彩矩阵时会报错。当前未接入 `NV12M`、NV21、P010 和厂商分块存储。
- 回放目录放置 `front.nv12`、`right.nv12`、`back.nv12`、`left.nv12`、`calibration.json` 和 `vehicle.csv`。四个原始文件必须帧数相同，逐帧紧密排列 Y 和 UV，无文件头、行填充和尾部填充。每路 1920×1080 每帧 3,110,400 字节。程序只读映射文件，使用期间不要截断或覆盖。
- 默认以标定分辨率发送原始 NV12。协议沿用输入帧号、曝光时钟和车身信号，用图像标志位 `0x04` 标记 NV12，和 JPEG 输入标志互斥。元数据补零到 128 字节边界，依次发送四路 Y、UV。接收端按已验证的标定计算各平面长度，拒绝残缺或多余字节。
- 紧密排列的原图通过 `sendmsg` 直接引用八个平面。行尾有填充时仅整理对应平面。板端直接接收到三组循环复用的 DVPP 内存，原始 NV12 跳过 JPEGD，由 VPC 处理转色和可选缩放，输出直接供重映射使用。`NV12` 和 `direct_nv12` 分别统计收到的原始图像数和 VPC 直接读取接收内存的图像数。地址不属于接收槽、步长不合规或平面分散时，硬件适配器使用对齐的备用区。
- 单独调用核心或使用 CPU 服务时，`ImageSet::asBgr()` 通过 OpenCV 转色。

四路原图每组 12,441,600 字节，每秒 30 组的净载荷为 373.25 MB/s，约 2.99 Gbit/s。带宽受限时，`--analysis-width 320` 让车机分别缩小 Y 和 UV，按 320×180 发送 NV12，分析图像细节会减少。调整后的宽高都须为偶数。另一种选择是 `--analysis-jpeg`，车机将 NV12 转色后并行编码四路 JPEG，板端用 JPEGD 硬解码。此选项保留原始尺寸，传输有损，码率随画面变化。两种配置均保留车机本地高清图像。服务端 `--processing-width` 作用于接收之后，无法降低上行带宽。

```sh
# 先启动算法服务。可在同一块板上运行基准程序以测量原始 NV12 回环吞吐。
osv-avm-benchmark /path/to/nv12 --input-format nv12 --fps 30 --near \
  --avm-service 127.0.0.1:7447 --pipeline 2 --repeat 20
# 在车机上使用原始 NV12 回放，发送小尺寸 NV12 分析图。
osv-avm-benchmark /path/to/nv12 --input-format nv12 --fps 30 \
  --avm-service 127.0.0.1:7447 --analysis-width 320 --pipeline 2 --jpeg-layers
# 在车机上以 90 组 NV12 回放循环十次，按原尺寸压缩后送入板端。
osv-avm-benchmark /path/to/nv12 --input-format nv12 --near --analysis-jpeg \
  --avm-service 127.0.0.1:7447 --pipeline 2 --repeat 10 --jpeg-layers
```

### 四路 1080p 的异步处理

`osv-avm-benchmark` 可用 `--mjpeg-passthrough` 直接发送录像中的原始 JPEG 包，需 OpenCV 支持原始 MJPEG 包读取。NV12 可直接发送 Y、UV 平面，也可用 `--analysis-jpeg` 转换并压缩。板端采集时，Linux 座舱通过 `OSV_BOARD_STREAM` 接收视频和结果。

| 阶段 | 数据处理与所有权 |
| --- | --- |
| 回放工具 | 原始 MJPEG 包由采集帧持有。`sendmsg` 聚集写入消息头、长度和四个包，省去二次编码及应用内拼包复制。带宽受画面复杂度和相机压缩质量影响。 |
| 板端接收 | 接收线程将负载直接读进三个循环复用的 DVPP 缓冲区之一。四个 JPEG 视图引用该负载。全部图像解码完成后才将帧组交给核心。 |
| 硬件处理 | JPEGD 批量提交四路图像，输出 NV12。VPC 直接读取该缓冲区，做颜色转换和可选缩放。重映射通过已登记的 BGR 设备地址读取输入。投影和预警在同一会话按序更新，下一组可同时解码。 |
| 回传 | 默认只发送结构化结果。启用 `--jpeg-layers` 后，按需用 [JPEGE](https://www.hiascend.com/document/detail/en/canncommercial/850/API/appdevgapi/aclcppdevg_03_0723.html) 压缩轮毂、车底彩色图层，二值有效掩码按位无损打包。 |

零拷贝覆盖板端接收后的 JPEG 数据引用、JPEGD 到 VPC、VPC 到投影输入。TCP 内核收发、投影结果写入 CPU 拼接区和回传彩色层编码准备仍有数据移动。板端日志中的 `direct_inputs` 统计直接读取设备缓冲区的投影次数。

- `--pipeline N` 限制基准工具等待结果的帧组数，范围 1 到 8，默认 1。深度增加可能提高吞吐，也会增加排队时间。在途图像与结果按帧号和曝光时间配对。回放在结束或循环前收齐全部结果。
- 服务端 `--processing-width` 默认 0，保留传入分辨率。可设为 640 让板端处理 640×360。使用 `--software-codec` 可对照软件编解码。启用硬件时，`JPEGD` 和 `JPEGE` 计数仅含成功的硬件调用。对不满足硬件尺寸要求的回传图层使用软件编码。
- 普通 BGR 输入的 `--analysis-width` 默认 640，0 表示标定分辨率，车机按像素中心等比例调整焦距和主点。默认传送 BGR8，`--analysis-jpeg` 开启质量 90 的 JPEG 压缩。精确回归时关闭有损压缩，用同机 CPU 服务和 `--compare` 比对图层、掩码及所有结果字段。

### 跨设备回放基准

以下命令使用四路 MJPEG 回放目录。该目录需有`front.avi`、`right.avi`、`back.avi`、`left.avi`、`calibration.json` 和 `vehicle.csv`，车机另需相匹配的 `surface.bin.z`。算法服务持续运行，每次接受一个客户端。

```sh
bin=build/benchmark
replay=build/validation/quad-1080p
"$bin/osv-avm-benchmark" "$replay" --near --avm-service 127.0.0.1:7447 \
  --mjpeg-passthrough --pipeline 2 --repeat 10
"$bin/osv-avm-benchmark" "$replay" --near --avm-service 127.0.0.1:7447 \
  --mjpeg-passthrough --pipeline 2 --repeat 10 --jpeg-layers
```

基准工具的 `--repeat` 连续回放多次，帧号和时钟持续前进，保留信号相对曝光的采样年龄。`--target-fps 30` 可按 30 组/秒节拍发送。`--all-layers` 请求未压缩的所有图层，`--jpeg-layers` 请求压缩的所有图层。

复测时同时记录处理吞吐和单组延迟。每秒处理 30 组时，单组延迟仍可能超过 33.3 ms。实车验收需使用目标相机的码率、曝光同步方式和实际显示链路。

## 昇腾硬件加速

`osv_avm_core` 通过 [RemapBackend 接口](../src/core/include/avm/RemapBackend.h) 调用可选的硬件实现，不包含 CANN 头文件。默认的 `Processor(config)` 使用 OpenCV。应用可以在创建处理器时注入 [昇腾后端](../src/backends/ascend/AscendRemap.cpp)，车型配置、逐帧输入、输出和仿真桥都无需修改。自有程序链接 `osv_avm_ascend` 后可以这样创建会话。

```cpp
#include "backends/ascend/AscendRemap.h"
#include "avm/Processor.h"

auto backend = avm::createAscendRemap();
avm::Processor processor(config, backend);
auto result = processor.process(images, signals);
auto stats = backend->stats();
```

- 在设备 0 上以 `ACL_DEVICE` 模式运行。每个处理器使用独立的后端实例，在同一线程创建、调用和释放。进程共享 ACL 和媒体系统，采集会话独占 VPC 通道。
- 鸟瞰、近车高密度地面、3D 纹理、单路和广角视图共用标定生成的坐标。后端按 OpenCV 的 1/32 像素精度生成并缓存各路查找表，使用 [DVPP VPC 重映射](https://www.hiascend.com/doc_center/source/zh/canncommercial/900/API/dvpp/aclcppdevg_03_0666.html) 做双线性采样。切换分辨率会重建相关映射。首次显示可提前调用 `panorama().prepareSingle(...)`。
- 重映射模块的输入和输出均为 CPU 可读的 BGR8 图像，原始 NV12 在此之前由 VPC 转换。支持非连续行和子矩阵。普通内存输入通过可复用缓冲区上传。服务模式下，已登记的 DVPP 图像可直接投影，结果写回目标区域。硬件编解码路径使用 VPC 转色和可选缩放，接缝处理、融合、运动补偿和辅助检测仍由 CPU 处理。
- `OSV_AVM_BACKEND` 适用于算法服务、`osv-avm` 和回放基准。默认 `auto` 在编译了昇腾后端时尝试初始化，失败时回退到 CPU。`cpu` 禁用加速，`ascend` 要求初始化成功。编入昇腾后端的程序启动时需要 CANN 动态库。映射尺寸不支持或准备失败时，该区域使用 OpenCV。运行时通道出错会停用该通道，当前帧由 CPU 补算。

### 板端构建与回放

以下命令适用于已安装 CANN 和 mxVision OpenCV 的板端环境，无需 SDL、Qt 或 Isaac Sim。需要 GLM 的头文件和 CMake 配置。若未全局安装，可用 `-Dglm_DIR=/path/to/share/cmake/glm` 指定路径。使用常规 OpenCV 开发包的设备应去掉 `OSV_USE_MXVISION_OPENCV`，该选项专用于板上采用旧版 libstdc++ ABI 的 `libopencv_world.so`。

```sh
export LD_LIBRARY_PATH="/usr/local/Ascend/cann/lib64:/usr/local/Ascend/mxVision/opensource/lib:/usr/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cmake -S . -B build/ascend -DCMAKE_BUILD_TYPE=Release \
  -DOSV_BUILD_AVM=OFF \
  -DOSV_BUILD_ASCEND=ON -DOSV_USE_MXVISION_OPENCV=ON -DOSV_BUILD_AVM_BENCHMARK=ON
cmake --build build/ascend --parallel 2
ctest --test-dir build/ascend --output-on-failure
OSV_AVM_BACKEND=ascend build/ascend/osv-avm-benchmark /path/to/replay --compare --views
```

普通视频回放目录包含 `front.avi`、`right.avi`、`back.avi`、`left.avi`、`vehicle.csv` 和 `calibration.json`。原始 NV12 回放使用[同名的 `.nv12` 文件](#四路-nv12-输入)和 `--input-format nv12`。可选 `--vehicle-config <车型JSON>`、`--frames N` 和 `--near`（高密度车底历史）。

`--compare` 将同一组输入交替送入 CPU 与硬件处理器，逐帧比对鸟瞰、覆盖掩码、车底、已知区域、预警和自动视图。加上 `--views` 会额外生成并比对 960×600 前视、960×600 后广角和 3D 碗面纹理。像素差异、预警或自动视图差异、未执行硬件重映射、映射被拒绝或执行失败都会返回非零退出码。省略 `--compare` 只运行选定后端。

`core` 计时覆盖 `process()`，`views` 单独统计三种额外投影的合计时间。首帧单列，其余帧给出均值、P50 和 P95。计时排除会话构造、解码、信号读取、画面对比和显示。板端首次创建视图查找表的开销包含在对应的首帧时间内。

## 座舱操作

Linux 和 Android 使用同一套 Flutter 界面。详见[启动和交互](cockpit-v2.md#启动和交互)、[透明底盘](cockpit-v2.md#透明底盘)和[录像目录](cockpit-v2.md#录像目录)。

## 车型与泊车轨迹配置

复制[车型 JSON 示例](../config/avm-vehicle.example.json)并填入实车或仿真车架的参数。命令行工具使用 `--vehicle-config`。Linux 座舱通过 `OSV_VEHICLE_CONFIG` 加载配置。更换几何、车型或标定时，使用同一配置[重新打包场景](#构建和启动车机)。

```sh
python3 tools/isaac_sim/run_tokyo_cockpit.py --scenario corner --vehicle-config config/avm-vehicle.example.json
```

| 字段 | 含义 |
| --- | --- |
| `vehicle.wheelbaseM` | 前后轴中心的距离。动态轨迹以车轮转角和轴距计算后轴曲率。 |
| `vehicle.bodyWidthM` | 车身宽度。 |
| `vehicle.frontOverhangM`、`vehicle.rearOverhangM` | 前轴至前保险杠、后轴至后保险杠的距离。两项与轴距相加得到车长。 |
| `vehicle.wheelRadiusM` | 可选的车轮滚动半径。省略时使用 0.34 m。 |
| `guides.frontRangeM`、`guides.rearRangeM` | 以前方或后方保险杠为起始位置，沿车辆预测行程取样的末端距离。 |
| `guides.bumperGapM` | 两端轨迹从对应保险杠起留出的距离。 |
| `guides.sideMarginM` | 每侧白线中心超出车身外廓的距离。两条线的中心间距为车宽加两倍余量。 |
| `guides.lineWidthM` | 轨迹线的标称地面宽度。 |
| `guides.rearMarkerM` | 镜像后视虚线对应的倒车行程，须大于 `bumperGapM` 且小于 `rearRangeM`。 |
| `rendering.nativeGeometry` | 使用外部车模的原生几何，需要同时指定 `files.model`。 |
| `rendering.turnAssistSteeringDeg` | Linux 座舱在未打灯时触发[左右转辅助](cockpit-v2.md#左右转辅助)的前轮角绝对值，单位为度。取值 0～60，省略或设为 0 时只按转向灯触发。仅 D 挡行驶且车速低于待机阈值时生效。回正至触发角的一半以下，按相机时间保留约 1 秒。 |

`rendering` 及其字段均可省略，省略项采用默认值。车型尺寸和轨迹距离使用米。车型尺寸以前后保险杠中点作为车身纵向原点。轨迹、底盘运动补偿、车道偏离预测、拼接遮罩、雷达标记和轮毂取景均共享车型几何。转角输入是左转为正的等效前轮角度（°）。使用方向盘角度信号时，在 CAN 信号映射中按车型的转向传动比转换。座舱的 2D、3D 和校正画面从同一组地面轨迹投影，车模的前后轴、前后悬和车轮半径随车型参数调整。诊断图的倒车彩线使用同一轨迹算法。

### 传感器、阈值和资源

`parking`、`algorithms` 和 `files` 均为可选项。保留原有的 `vehicle`、`guides`，按需添加下面的字段。此例有两个探头，依次对应 `sonar0` 和 `sonar1`。

```json
{
  "parking": {
    "sonar": [
      {"side": "left", "xM": 0.4, "yM": 1.05, "yawDeg": 90},
      {"side": "rear", "xM": -2.4, "yM": 0, "yawDeg": 180}
    ]
  },
  "files": {
    "calibration": "cameras.json",
    "canMap": "can.json",
    "surface": "surface.bin.z",
    "model": "model.glb"
  }
}
```

- `xM` 向前为正，`yM` 向左为正，`yawDeg` 从车头方向向左为正。`side` 指定关联相机，可选 `front/right/rear/left`。省略布局或使用空数组时按前后保险杠各四个探头生成。没有测距时可省略对应的信号。
- `parking.closeM/nearM/maxRangeM` 控制标记颜色、近障提示音和最远有效距离。`obstacleEnterM/obstacleExitM` 控制近障唤起和退出距离，`obstacleSpeedKmh/standbySpeedKmh` 控制唤起速度上限和待机速度。
- `algorithms` 下的 `laneSpeedKmh`、`movingMaxSpeedKmh`、`blindDistanceM` 控制车道、移动目标和盲区阈值。`terrainHistorySeconds` 默认 12 秒，停车暂停计时。车速从零开始且低于 0.2 km/h 时，先过滤短暂的非零脉冲，持续 0.25 秒后按实际速度积分。地面有效时，按行驶时间与按累计路程折算的时间取较小值，路程基准为车身对角线加前后两侧阴影带。完全没有地面观测时，行驶中仍按原时限失效。车身信号无效或曝光间隔超过 0.5 秒会清空地面历史。`maxSignalAgeSeconds` 控制车身信号最大年龄，`balanceIntervalFrames` 指定每隔多少组曝光更新颜色增益。命令行 `--lane-speed` 优先。
- `files` 中的相对路径以车型 JSON 所在目录为基准。命令行显式路径优先，`--replay` 默认使用录像目录中的标定。场景编译器可使用外部 GLB，坐标按 +Z 向前、+X 向左、+Y 向上，支持单张内嵌底色贴图。四个轮组网格名为 `wheel_FL_mesh`、`wheel_FR_mesh`、`wheel_RL_mesh`、`wheel_RR_mesh`，缺少独立轮组时显示静态车模。
- `run_tokyo_cockpit.py --vehicle-config` 会把同一配置传给数据生成端和车机。Tokyo Street 和右弯场景按配置布置超声波，右弯运动按轴距和后轴偏移计算，传感器 USD 仍需匹配标定。已打包场景保留包内标定、映射和预录运动信号。

## 无窗口回放与诊断

`osv-avm` 输出事件、合成图像和录像。诊断工具需要 OpenCV、GLM 和 SDL2，只有 `--audio` 会开启提示音。

```sh
cmake -S . -B build/avm -DCMAKE_BUILD_TYPE=Release -DOSV_BUILD_AVM=ON
cmake --build build/avm --parallel
build/avm/osv-avm --demo --view bird --snapshot build/avm/bird.png
build/avm/osv-avm --replay build/parking --view auto --guides dynamic \
  --output build/avm/parking.avi --events build/avm/parking.jsonl
```

合成源和静态图像默认处理一组。`--frames N` 指定组数，`--loop` 循环回放。用 `--view`、`--guides`、`--azimuth`、`--elevation` 配置诊断图。`--controls` 读取按时间排序的文本，每行依次填写秒数、视图、轨迹模式和相对方位角。支持的参数见 `osv-avm --help`。

## 画面和触发条件

| 功能 | 应用行为 |
| --- | --- |
| 鸟瞰拼接 | 使用四摄像头内外参投影到地面，对重叠像素按方向和边界距离加权，并从重叠区域估计各颜色通道增益。诊断图的分析画布从车身向前、后各延伸约 4.25 m，向左、右各延伸约 3.9 m。 |
| 单侧、广角和 3D | 普通前视使用 120° 水平视野的 Panini 投影，保留部分鱼眼曲率，轨迹和雷达标记共用同一投影。左右和后视仍为 100° 透视投影。三分屏广角的虚拟视野合计 184°。3D 使用带鱼眼纹理的碗面，车轮按车辆行程滚动，前轮跟随转角。 |
| 自动视图 | 倒挡进入鸟瞰与后视分屏。低速时优先显示近障所在的前视或后视，其次是单侧转向灯对应的同侧后方 3D 分屏。前进达到 25 km/h 时显示前视待机。按车身 AVM 键可切换鸟瞰，倒挡或高速会解除手动鸟瞰。 |
| 轨迹与透明底盘 | 倒挡用后轴单轨模型计算后保险杠两侧的预测路径，鸟瞰和后视显示同一组世界坐标。透明底盘根据车速、挡位和前轮转角，把先前看到的地面存入局部地图。停车时保留历史，诊断图用斜线标出尚未观测或已失效的区域。 |
| 超声波与盲区 | 鸟瞰显示近障标记，校正画面投影与当前相机关联的同一组标记。默认使用八个探头。0.5 m 以内为红色，0.5–1.1 m 为琥珀色，1.1–3 m 为绿色。侧后雷达目标在 6 m 内触发相应方向的盲区提示。 |
| 移动物体与车道偏离 | 泊车或不高于 12 km/h 时，用车辆运动补偿后的连续画面检测移动区域。前进速度达到 50 km/h 时，从拼接图拟合白色或黄色车道边缘，通过接近速度和转角预测约半秒内的越线。对应方向的转向灯抑制偏离提示。`--lane-speed` 可改速度阈值。预警显示在状态栏，移动目标同时在鸟瞰中标框，可用 `--audio` 输出提示音。 |
| 四路行车记录 | 原始鱼眼按前、右、后、左排成四格，保留宽高比并叠加车速、挡位和回放时间。输出为 1280×720 MJPEG/AVI，可分段和循环覆盖。 |

示例车型的长、宽及轴距为 4.95、2.25、2.703 m。地面重建采用平面和无侧滑运动模型。明显坡度、车身俯仰、打滑或移动物体进入盲区会影响历史影像的位置。移动检测使用图像变化，高出地面的静止物体和曝光突变也可能触发提示。

## 摄像头、车辆信号与录像

`--replay DIR` 读取 `front.avi`、`right.avi`、`back.avi`、`left.avi`、`calibration.json` 和 `vehicle.csv`。各路也可通过 `--input FRONT RIGHT REAR LEFT --calibration FILE` 单独指定，支持图像、视频或四个 V4L2 采集设备。回放以共同时间原点对齐，时戳相差超过半帧或有一路提前结束会报告错误。时间戳不可用的文件依赖等帧率、等起点的采集。

标定 JSON 的 `cameras` 包含 `FRONT`、`RIGHT`、`BACK`、`LEFT` 四项。每项的 `imageSize` 为宽、高，`intrinsics` 为像素单位的 `[fx,fy,cx,cy]`。`cameraWorld` 为以米计的相机中心，`worldFromOptical` 为 3×3 旋转矩阵，从光学坐标（右、下、前）变换到车身坐标（前、左、上），原点是车身中心的地面投影。`EQUIDISTANT` 使用四个径向系数，`MEI` 使用 `[k1,k2,p1,p2]` 和 `xi`。仿真采集会导出完整标定文件。

用[四路标定操作指南](calibration_workflow.md)生成上面的 JSON，并用独立地面板检查误差。在线功能默认关闭。`--online-calibration monitor` 记录四条拼缝的误差，`candidate` 将通过复核的外参另存为新文件。`osv-avm` 另支持 `auto` 在后台准备候选投影，满足[更新条件](calibration_workflow.md#更新条件)后在帧间切换。接受与回退均保留行驶位姿、车轮转角和泊车状态，车底纹理按新投影重新积累。座舱采用固定 GPU 映射，更新标定时应配套生成映射并重新打包场景。靶板选型和精度依据见[四路鱼眼环视标定方案调研](calibration.md)。

若四角纹理稀少，`candidate` 和 `auto` 可利用[纵向标线](calibration_workflow.md#弱纹理下的偏航校正)检查相对偏航。事件中 `model=marking_yaw` 且 `status=verified` 表示四路偏航方向一致，保留当前投影。仅在定位到单台相机的偏航偏差并通过独立复核后，才会报告 `accepted`。这项核验不覆盖全部外参。

`--telemetry` 读取时间严格递增的 CSV。首行如下。

```csv
time,gear,speed,steering,turn,avm,sonar0,sonar1,sonar2,sonar3,sonar4,sonar5,sonar6,sonar7,blindLeft,blindRight
```

`time` 是从视频起点开始的秒数，`gear` 为 P/R/N/D，`speed` 为非负 km/h，`steering` 为前轮角度，左转为正。`turn` 以 0/1/2/3 表示关闭、左、右和双闪，`avm` 为 0/1 按键状态。默认八路超声波以前四后四排列，每组按车辆左到右排序。可根据探头数量调整 CSV 的 `sonar0` 到 `sonarN` 连续列。距离以米计，负值表示未知。车身信号默认超过 0.5 秒未更新即失效。

Linux 支持只读 SocketCAN，也可用十六进制 CAN 帧回放。映射按车型配置标识符、位起点、长度、端序、符号、比例和偏移，支持标准帧和扩展帧。示例中的 CAN 挡位值 0/1/2/3 对应 P/R/N/D。可在映射文件顶层设置 `gearValues`，为 P、R、N、D 分别指定互不相同的整数编码。现场采集使用 V4L2 时间戳对齐 SocketCAN 内核收包时间，设备时间戳不可用时回退到帧组取回时间。[示例信号表](../config/avm-can.example.json)

```sh
./build/avm/osv-avm --replay build/parking --can-replay frames.txt --can-map config/avm-can.example.json
./build/avm/osv-avm --input /dev/video0 /dev/video1 /dev/video2 /dev/video3 \
  --calibration rig.json --can can0 --can-map my-vehicle.json --events build/avm/camera.jsonl
```

CAN 回放每行依次是秒数、十六进制 ID 和数据。比如 `0.000 100 010201`。扩展帧使用八位 ID。`--capture-standard pal|ntsc` 和 `--output-standard pal|ntsc` 供支持相应制式的驱动使用。`--video-out /dev/videoN --output-size 1280x720` 使用 V4L2 打包 YUV422 输出。CVBS/AHD 需要采集或编码桥，LVDS 需要已接入系统显示栈的屏或桥接设备。

外接 FAT32 存储可用 `--record 挂载目录 --segment-seconds 60 --capacity-mb 32000` 开始录像。应先创建或挂载目录。容量按十进制 MB 计，单文件在 512 MiB 附近轮转，保留写入空间。回收只匹配本程序的分段名。同一目录同时仅允许一个录制进程。`--output display.avi` 另存合成诊断画面，`--snapshot frame.png` 保存末帧，`--events events.jsonl` 记录每帧视图、预警、底盘覆盖率和显示处理耗时。

## 用 NVIDIA Isaac Sim 复现

采集脚本在本机 NVIDIA GPU 上运行 Isaac Sim 6.2，将车辆沿可重复的运动路径移动，渲染四路 640×480 RTX 鱼眼，导出视频、传感器标定、车身信号与独立的车辆位姿。默认生成含车道线、路桩、地面标记和移动目标的 USD 场景。提供已有 USD 时，把其路径放在输出目录之前，四台相机位于 `/World/Ego/Sensors/CAM_FISHEYE_{FRONT,RIGHT,BACK,LEFT}`。每次采集和验收使用新输出目录。

```sh
isaac_python=/path/to/isaacsim/python.sh
"$isaac_python" --no-ros-env tools/isaac_sim/capture_avm_drive.py build/parking --fps 30
"$isaac_python" --no-ros-env tools/isaac_sim/capture_avm_drive.py build/lane --fps 30 --scenario lane
python3 tools/isaac_sim/verify_avm_drive.py build/avm/osv-avm build/parking build/lane build/avm-check
./build/avm/osv-avm --replay build/parking --output build/avm/parking.avi
```

采集与验收需要 FFmpeg，验收脚本使用系统 Python 的 OpenCV 和 NumPy。脚本核对地面标记的实际像素位置、左右打轮时两块屏幕的轨迹、同一输入旋转一周后的画面，以及实际压线前的报警时刻。输出包括 `avm-replay.mp4`、`views.jpg`、`report.json`、逐帧事件和四路原始录像。超声波和侧后雷达距离由场景信号注入。车端电气、环境指标、物理总线与摄像头到屏幕的端到端延迟需要配套 ECU、传感器和屏幕测量。
