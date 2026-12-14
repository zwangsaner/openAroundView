# OpenSurroundView

OpenSurroundView 将乘用车前、右、后、左四路鱼眼画面拼成鸟瞰和 3D 环视。座舱支持实时视频和同步回放，可根据转向灯、挡位和障碍物距离自动切换视图。

[运行座舱](#运行座舱) · [接入四路数据](docs/cockpit-v2.md#接入四路数据) · [车型配置](docs/vehicle_profiles.md) · [运行与验收指南](docs/avm.md) · [Isaac Sim 实时仿真](#isaac-sim-实时仿真)

## 座舱展示

截图来自 Linux 座舱的 [Tokyo Street 内置演示](#座舱资源)和 [NVIDIA City Demo 四路仿真回放](docs/avm.md#nvidia-city-demo-交通场景)。点击图片查看 1280 × 720 原图。

| 车辆展厅 · 切换车漆 | 3D 环视 · 自由旋转 |
| :---: | :---: |
| [![座舱主页展示深海蓝小米 YU7 和智能全景泊车入口](docs/screenshots/home.webp)](docs/screenshots/home.webp) | [![从车后方观察 Tokyo Street 的车道和路缘](docs/screenshots/orbit.webp)](docs/screenshots/orbit.webp) |

### 左右转辅助

车速低于车型设定的待机阈值时，单侧转向灯会触发分屏。左窗保持车头朝上的鸟瞰，右窗从同侧后方 45° 看向车身。连续变向时右窗直接换侧，双闪不触发。转向结束后恢复之前的手动视图和观察角度。

| 左转 · 左后方 3D | 右转 · 右后方 3D |
| :---: | :---: |
| [![左转时右窗显示左侧车轮与白色车道线](docs/screenshots/turn-left.webp)](docs/screenshots/turn-left.webp) | [![右转时右窗切到右后方，左窗仍为鸟瞰](docs/screenshots/turn-right.webp)](docs/screenshots/turn-right.webp) |

在内置演示中，打开主页右上角的 **设置 → 模拟信号**，点「左转」或「右转」。底栏可以换侧、切到同侧摄像头或退出模拟。

<details>
<summary>查看模拟入口、左右侧摄像头和转角触发条件</summary>

| 环视设置 | 右转模拟 |
| :---: | :---: |
| [![设置面板中的左转、右转、倒挡和障碍物模拟按钮](docs/screenshots/settings.webp)](docs/screenshots/settings.webp) | [![右转模拟时底栏提供左右换向和退出模拟按钮](docs/screenshots/turn-demo.webp)](docs/screenshots/turn-demo.webp) |
| **左侧摄像头** | **右侧摄像头** |
| [![转向辅助切换到左侧校正影像](docs/screenshots/turn-left-camera.webp)](docs/screenshots/turn-left-camera.webp) | [![转向辅助切换到右侧校正影像](docs/screenshots/turn-right-camera.webp)](docs/screenshots/turn-right-camera.webp) |

YU7 City Demo 的轨迹没有转向灯信号，因此仿真配置也允许前轮转角触发辅助视图。D 挡行驶且低于待机车速时，前轮转角达到 5° 即触发，回正到 2.5° 以下约 1 秒后退出。其他车型默认只按转向灯触发。[左右转配置](docs/cockpit-v2.md#左右转辅助)

</details>

<details>
<summary>查看近障预警和倒挡优先切换</summary>

倒挡优先于障碍物预警，预警优先于转向辅助。退出倒挡后，如果预警或转向信号仍然有效，座舱会重新显示对应的视图。

| 前方障碍物 | 右侧障碍物 |
| :---: | :---: |
| [![模拟前方障碍物距离 0.60 米，右窗切到前视](docs/screenshots/alert-front.webp)](docs/screenshots/alert-front.webp) | [![模拟右侧障碍物距离 0.60 米，右窗切到右视](docs/screenshots/alert-right.webp)](docs/screenshots/alert-right.webp) |
| **挂入倒挡** | **预警期间挂入倒挡** |
| [![挂入 R 挡自动显示鸟瞰和后方影像](docs/screenshots/reverse.webp)](docs/screenshots/reverse.webp) | [![倒挡优先显示后视，顶部保留障碍物距离提示](docs/screenshots/reverse-alert.webp)](docs/screenshots/reverse-alert.webp) |

</details>

### 泊车与透明底盘

点主页的「环视」进入泊车分屏。点左窗放大鸟瞰，点右窗放大单路，点鸟瞰图上的方向按钮切换摄像头。

| 泊车分屏 · 前视轨迹 | 全屏鸟瞰 · 车道标线 |
| :---: | :---: |
| [![泊车分屏左侧显示鸟瞰，右侧前视叠加黄色轨迹线](docs/screenshots/parking.webp)](docs/screenshots/parking.webp) | [![鸟瞰视图中车身遮住了地面直行箭头](docs/screenshots/bird.webp)](docs/screenshots/bird.webp) |
| **透明底盘 · 鸟瞰** | **透明底盘 · 3D 环视** |
| [![开启透明底盘后，从上方看到车底的直行箭头](docs/screenshots/underbody-bird.webp)](docs/screenshots/underbody-bird.webp) | [![从后方斜视透明车身下的路面箭头和车轮](docs/screenshots/underbody-orbit.webp)](docs/screenshots/underbody-orbit.webp) |

开启「透明底盘」后，座舱根据车辆运动，把摄像头之前拍到的路面拼合到车底。图中的直行箭头来自历史画面，后来进入车底的物体不会显示。内置 A/B 静态采样仅提供车身透明度预览。[透明底盘的显示条件](docs/cockpit-v2.md#透明底盘)

<details>
<summary>查看前后轮特写与左右分屏</summary>

| 左右前轮 | 左右后轮 |
| :---: | :---: |
| [![前轮视图并排显示左右前轮与车道线](docs/screenshots/wheels-front.webp)](docs/screenshots/wheels-front.webp) | [![后轮视图并排显示左右后轮与车道线](docs/screenshots/wheels-rear.webp)](docs/screenshots/wheels-rear.webp) |
| **鸟瞰与左视** | **鸟瞰与右视** |
| [![泊车分屏选择左侧，右窗显示路旁绿化带](docs/screenshots/split-left.webp)](docs/screenshots/split-left.webp) | [![泊车分屏选择右侧，右窗显示路缘和出入口](docs/screenshots/split-right.webp)](docs/screenshots/split-right.webp) |

</details>

<details>
<summary>对比单路校正、广角、原始鱼眼和轨迹线</summary>

| 校正 | 广角 |
| :---: | :---: |
| [![前置摄像头经过畸变校正的道路画面](docs/screenshots/camera-corrected.webp)](docs/screenshots/camera-corrected.webp) | [![同一前置摄像头的广角视图，左右展开路旁区域](docs/screenshots/camera-wide.webp)](docs/screenshots/camera-wide.webp) |
| **原始鱼眼** | **前视轨迹线** |
| [![前置摄像头未经校正的鱼眼原图](docs/screenshots/camera-raw.webp)](docs/screenshots/camera-raw.webp) | [![四路行驶回放中前视画面叠加两条黄色轨迹线](docs/screenshots/camera-guides.webp)](docs/screenshots/camera-guides.webp) |

</details>

### 行车记录仪与座舱控制

<details>
<summary>查看四路监看、录像库和驻车回放</summary>

从「记录仪」进入四路监看或开始录制。停止录制、车辆停稳并挂入 P 挡后，可从录像库打开片段，拖动进度条或选择单路回放。

| 录像库 | 四路监看 |
| :---: | :---: |
| [![记录仪面板显示已完成的最新录像](docs/screenshots/recorder.webp)](docs/screenshots/recorder.webp) | [![录制期间同时查看前、右、后、左四路鱼眼画面](docs/screenshots/quad.webp)](docs/screenshots/quad.webp) |
| **四路同步回放** | **单路回放** |
| [![驻车时同步回放四路录像，底栏显示播放进度](docs/screenshots/replay.webp)](docs/screenshots/replay.webp) | [![在同一段录像中放大前路画面](docs/screenshots/replay-front.webp)](docs/screenshots/replay-front.webp) |

</details>

<details>
<summary>查看夜间主题和双区空调模拟</summary>

| 夜间主题 · 石榴红 | 双区空调 · 模拟控制 |
| :---: | :---: |
| [![夜间模式下的石榴红 YU7 展厅](docs/screenshots/night.webp)](docs/screenshots/night.webp) | [![双区空调模拟面板显示主驾和副驾温度及风量](docs/screenshots/climate.webp)](docs/screenshots/climate.webp) |

</details>

## 运行座舱

Linux 和 Android ARM64 共用一套 Flutter 界面。展厅使用 Filament，环视使用原生 GL/GLES 渲染器。先按[构建与验收指南](docs/cockpit-v2.md)配置 SDK，再在仓库根目录运行以下命令。

```sh
tools/cockpit/build.sh linux
cockpit/build/linux/x64/release/bundle/osv_cockpit
```

默认加载内置 Tokyo Street 采样。Linux 可[接入四路回放或板端视频流](docs/cockpit-v2.md#接入四路数据)。运行 `tools/cockpit/build.sh android` 构建 ARM64 测试包，运行 `tools/cockpit/build.sh check` 检查原生代码和 Flutter。

## 代码结构

[车型接入与缓存复用](docs/vehicle_profiles.md)提供网格、车身轮廓、传感器和资源清单示例，以及四路、六路和八路几何拼接工具。实时车机和板端协议沿用四路。

算法对外提供 [`avm::Processor`](src/core/include/avm/Processor.h)。调用方传入车型配置、四路同步图像和车身信号。采集、网络和设备选择在核心之外完成。`src/core/` 可以单独复制到车端项目中构建。

| 目录 | 职责 |
| --- | --- |
| [`src/core/include/avm/`](src/core/include/avm/) | 公开头文件，包含输入输出、标定模型与硬件重映射接口。 |
| [`src/core/algorithm/`](src/core/algorithm/) | 投影、拼接、车辆运动、透明底盘、泊车轨迹和驾驶辅助。[模块分工与状态管理](docs/avm_architecture.md) |
| [`src/core/geometry/`](src/core/geometry/) | 碗面网格和相机模型实现，仅依赖 GLM。 |
| `src/backends/ascend/` | DVPP 重映射、图像转换、硬件编解码和缓冲区管理。 |
| `src/adapters/` | `avm/` 处理车型配置、采集、信号和录像，`transport/` 处理网络协议。 |
| `src/app/avm_service/` | 板端服务，接入直采、文件回放或硬件在环数据，管理算法会话。 |
| [`cockpit/`](cockpit/) | Flutter 界面、Linux 纹理注册与 Android Surface 和媒体控制。 |
| [`src/runtime/`](src/runtime/) | 原生状态、相机、同步视频输入和录像。平台经 [`osv_api.h`](src/bindings/osv_api.h) 访问。 |
| `src/rendering/avm/` 和 `src/rendering/filament/` | 标定环视、GPU 视频纹理和展厅车模。 |
| `src/app/avm/`、`src/platform/sdl/` | 无窗口的回放、诊断图输出及可选提示音。 |
| [`resources/cockpit/`](resources/cockpit/) | 座舱着色器、车模、署名和环境图。 |
| [`demos/synthetic/`](demos/synthetic/) | 生成合成鱼眼画面和示例车身信号，供命令行工具和测试使用。 |
| [`demos/cockpit/`](demos/cockpit/) | Tokyo Street 原始鱼眼图、标定和 GPU 映射。 |
| [`simulation/isaac/`](simulation/isaac/) | Isaac Sim 实时桥、硬件在环发送端及四路 1080p 仿真标定。 |
| `tools/avm/`、`tools/isaac_sim/` | 回放基准、离线映射生成、仿真场景和启动脚本。 |
| `tests/`、`config/`、`docs/` | 回归测试、车型配置示例、开发文档。 |

新建 C++ 文件按主要类型或职责命名，类型用 `PascalCase`，函数用 `lowerCamelCase`。目录和 Python 脚本用 `snake_case`。构建和仿真示例使用本地 `build/`，外部标定、回放和录像目录可通过命令行参数指定。[环视核心接口和车型配置](docs/avm.md#环视核心与车端接入)

## 算法与命令行工具

默认 CMake 构建提供环视核心，需要 CMake 3.22、C++11、GLM 和 OpenCV。启用 `OSV_BUILD_AVM` 可构建无窗口的 `osv-avm`，需要 SDL2 提供音频。以下命令用合成输入生成一张诊断图。

```sh
cmake -S . -B build/avm -DCMAKE_BUILD_TYPE=Release -DOSV_BUILD_AVM=ON
cmake --build build/avm --parallel
build/avm/osv-avm --demo --view bird --snapshot build/avm/bird.png
ctest --test-dir build/avm --output-on-failure
```

`OSV_BUILD_AVM_TOOLS` 启用映射导出和车型工具，`OSV_BUILD_AVM_SERVICE` 启用算法服务，`OSV_BUILD_AVM_BENCHMARK` 启用回放基准。接入车型时，给板端和座舱提供一致的四路标定、车型和映射。[车型示例](config/avm-vehicle.example.json) · [板端部署](docs/avm.md#板端算法服务与车机渲染) · [标定流程](docs/calibration_workflow.md)

## 座舱资源

内置 Tokyo Street 图像由 Niantic Spatial 的重建场景经 Isaac Sim 采集。[Tokyo Street 来源](https://huggingface.co/datasets/NianticSpatial/real2sim-sample-usdz-scenes) · [场景许可](https://creativecommons.org/licenses/by/4.0/)

展厅、2D 鸟瞰和 3D 环绕默认共用 Ddiaz Design 的 [2025 小米 YU7 车模](resources/cockpit/models/xiaomi-yu7/CREDITS.md)。该模型采用 CC BY-NC-SA 4.0，仅供非商业使用，分发改编模型时须署名并按相同许可共享。需要使用 [Taycan Turbo S 外观版](resources/cockpit/models/taycan-turbo-s/CREDITS.md)（CC BY 4.0）时可在构建时指定 `OSV_COCKPIT_MODEL=taycan-turbo-s`。[车机构建说明](docs/cockpit-v2.md)

车模按配置中的外廓和轮组位置适配，车漆、灯组、轮圈和卡钳分别处理。切换车模不改变相机标定、里程计和泊车轨迹参数。

## Isaac Sim 实时仿真

### Tokyo Street 实时驾驶

先构建 Linux 座舱，再构建传感器发送端、映射工具和本机算法服务。发送端需要 Qt5 Core 和 FFmpeg 开发包。

```sh
cmake -S . -B build/hil -DCMAKE_BUILD_TYPE=Release \
  -DOSV_BUILD_ISAAC_BRIDGE=ON -DOSV_BUILD_AVM_SERVICE=ON -DOSV_BUILD_AVM_TOOLS=ON
cmake --build build/hil --parallel
python3 tools/isaac_sim/run_tokyo_cockpit.py --fps 12
```

启动器等待 Isaac Sim 发布首组同步鱼眼图，再启动发送端、本机 CPU 服务和 Flutter 座舱。相机使用标定原始尺寸。默认车辆在 A、B 两点之间往返，单程 6 米。关闭座舱窗口即可停止采集。

可用 `--isaac`、`--scene`、`--rig` 指定 Isaac Sim 安装目录、场景和相机车架，用 `--hil-maps` 指定含 `calibration.json` 和 `surface.bin.z` 的目录。加上 `--hil-host <板端地址>` 可连接已启动的[硬件在环服务](docs/avm.md#isaac-sim-实时硬件在环)。启动器用所选标定、映射和车型生成本次会话的场景文件。

### Isaac Sim 城市右弯

```sh
python3 tools/isaac_sim/run_tokyo_cockpit.py --scenario corner
```

车辆先在直路上行驶，经过带路缘、护柱和沿街建筑的 90° 右弯，再驶过出口斑马线。单程约 31.8 米，后轴最小转弯半径 6.5 米，末端停车后沿原路倒回。四路鱼眼跟随车身旋转，采集程序从同次曝光的相机位姿恢复车辆位置和航向，车机接收对应的转向角和右转灯。右转灯触发[转向辅助](#左右转辅助)时，车机自动显示鸟瞰与右后方视图。自动视图解除后，可手动切换鸟瞰和 3D 环视。

首次启动生成 `build/isaac-corner/UrbanCorner.usda`。在 Isaac Sim 中打开这个文件并播放时间轴即可查看预设行驶动画，场景总览相机是 `/World/Overview`。启动器输出实时目录后，可从另一终端运行 `python3 tools/isaac_sim/verify_tokyo_live.py <实时目录> --corner`，检查四路曝光同步、入弯到出弯的航向变化和右转灯。

### Isaac Sim 新加坡实采街景

两段场景均取自新加坡纬壹科技城（one-north）的 nuScenes 实车采集。StreetWorld 用六路相机重建了街道和沿街建筑，项目将背景、天空和移动车辆转换为 Isaac Sim 6.2 可直接播放的 USDZ，并沿原车轨迹放置 Autoware 雷克萨斯车模。前、右、后、左四个鱼眼安装在车体外侧，随场景提供对应的车机标定。

| 实景包 | 行驶距离 | 时长 | 有轨迹的移动车辆 |
| --- | ---: | ---: | ---: |
| `build/isaac-real-street/Singapore-0009.usdz` | 185.5 米 | 19.25 秒 | 2 辆 |
| `build/isaac-real-street/Singapore-0061.usdz` | 91.7 米 | 19.19 秒 | 15 辆 |

在 Isaac Sim 的 **File → Open** 打开其中一个包，点击播放。选 `/World/Ego/RoadView` 用原采集车前相机的标定和姿态看道路，选 `/World/Ego/Chase` 从车后看雷克萨斯。也可以启动项目车机，查看同次曝光的四路鱼眼以及 2D、3D 环视。

```sh
python3 tools/isaac_sim/run_tokyo_cockpit.py --scenario streetworld --fps 12
python3 tools/isaac_sim/run_tokyo_cockpit.py --scenario streetworld --fps 12 --scene build/isaac-real-street/Singapore-0061.usdz
```

场景在采集车辆走过的路线附近细节最好，低位鱼眼、车后跟随和远离采集路线的视角可能有模糊或重影。主车和交通车辆按记录回放。转换保留了移动车辆的外观和刚体轨迹，省略了行人和骑行者的非刚体动画。碰撞面仅覆盖主车路线。街景适用 CC BY-NC-SA 4.0 和 nuScenes 使用条款，雷克萨斯车模适用 Apache-2.0。两个包均内含许可。[StreetWorld 实景与许可](https://huggingface.co/datasets/lvchangfu/streetworld-benchmark) · [nuScenes](https://www.nuscenes.org/nuscenes) · [Autoware 车模](https://github.com/autowarefoundation/sample_vehicle_launch/tree/93fb2600d3429059e428e0a54a97478080475b5d/sample_vehicle_description/mesh)

**重新生成场景**需要 Python 3.12、CMake、GLM 开发包和 Isaac Sim 6.2。以下命令在项目内建独立环境。每次只下载选中的路段，下载文件按固定版本和 SHA-256 校验。可以用 `--isaac` 指定 NVIDIA 安装目录，或用 `--exporter` 指向已构建的 `osv_export_bowl`。

```sh
uv venv --python 3.12 build/isaac-tools
uv pip install --python build/isaac-tools/bin/python numpy==1.26.4 usd-core==25.11 pycollada==0.9.3 opencv-python-headless==4.11.0.86 Pillow
uv pip install --python build/isaac-tools/bin/python --index-url https://download.pytorch.org/whl/cpu torch==2.7.1
build/isaac-tools/bin/python tools/isaac_sim/prepare_streetworld.py --clip 0009 --download
build/isaac-tools/bin/python tools/isaac_sim/prepare_streetworld.py --clip 0061 --download
```

### Isaac Sim 巴黎广场和 Pondicherry 夜景

| 场景包 | 车辆 | 路线 |
| --- | --- | --- |
| `build/isaac-hd/Bastille-Highland.usdz` | Tesla Model 3 Highland | 巴黎巴士底广场内的封闭铺装测试路线，环行 152.1 米 |
| `build/isaac-hd/Pondicherry-Juniper.usdz` | Tesla Model Y Juniper | 印度本地街道的夜景，沿两侧停放车辆之间行驶 26 米 |

用 Isaac Sim 6.2 打开 USDZ 并播放时间轴。可切换 `/World/Ego/RoadView`（前视）、`/World/Ego/Chase`（跟车）或 `/World/Ego/VehicleDetail`（车模近景）。两段街景是静态实采重建，车模按预设路线行驶。广场外侧和夜景镜头边缘可能看到采集造成的局部模糊或重影。车模也可以单独拖入场景，位于 `build/isaac-hd/Model3Highland.usdz` 和 `build/isaac-hd/ModelYJuniper.usdz`。

静帧输出为原生 3840 × 2160，四路鱼眼各为 2560 × 1920，同一组鱼眼使用相同的车辆位姿。在 RTX 显存有限时，将 4K 静帧和四张鱼眼图分开渲染。

```sh
~/isaacsim/6.2.0/python.sh --no-ros-env tools/isaac_sim/render_scan_images.py build/isaac-hd/Bastille-Highland.usdz --seconds 11.4 --output build/isaac-hd/final-images
~/isaacsim/6.2.0/python.sh --no-ros-env tools/isaac_sim/render_scan_images.py build/isaac-hd/Bastille-Highland.usdz --seconds 11.4 --output build/isaac-hd/final-images --view Front --view Right --view Back --view Left
python3 tools/isaac_sim/run_tokyo_cockpit.py --scenario scan --scene build/isaac-hd/Pondicherry-Juniper.usdz --fps 12
```

`prepare_scan_drive.py` 将指定的原始扫描 USDZ、转换后的车模 USD 和作者说明打包。场景源为 Niantic Spatial，适用 CC BY 4.0。Model 3 Highland 适用 CC BY 4.0，Model Y Juniper 适用 CC BY-NC 4.0，文件内含各自署名和修改记录。[实采场景与许可](https://huggingface.co/datasets/NianticSpatial/real2sim-sample-usdz-scenes) · [Model 3 Highland 署名](https://github.com/aditano/tesla-studio/blob/main/public/models/highland/CREDITS.md) · [Model Y Juniper 署名](https://github.com/aditano/tesla-studio/blob/main/public/models/juniper/CREDITS.md)

### Isaac Sim 卢森堡路网

卢森堡场景覆盖 2.5 × 2.5 公里，有 1,136 段有向道路、388 处路口和 44 处停车区域。道路和建筑轮廓来自 LuST，地形采用平面，建筑层高和立面由程序生成。SUMO 生成了主车与 8 辆交通车的行驶轨迹，主车全程约 3.38 公里，持续 10 分 26 秒。打开 `build/isaac-luxembourg/Luxembourg.usdz` 即可播放，`/World/Overview` 可俯瞰整片城区。[LuST 路网](https://github.com/lcodeca/LuSTScenario/tree/5edb7ecb9ad196c39172b6eb95d19ed789f4b1a6) · [OpenStreetMap 署名和许可](https://www.openstreetmap.org/copyright)

```sh
uv pip install --python build/isaac-tools/bin/python shapely==2.2.0 eclipse-sumo==1.29.0 sumolib==1.29.0
build/isaac-tools/bin/python tools/isaac_sim/prepare_luxembourg.py --download
python3 tools/isaac_sim/run_tokyo_cockpit.py --scenario luxembourg --fps 12
```

## Isaac Sim 静态环视对照

离线纹理对比使用 `quadratic` 和 `raised` 两种剖面，两者保留相同的平坦地面和外缘高度，只改变过渡带以比较鱼眼纹理采样。离线融合优先选局部采样密度较高的相机，在不同相机对同一位置的颜色差异较大时降低次要相机的权重。正交鸟瞰和透视环绕共用烘焙后的碗面纹理。

通过 `-DOSV_BUILD_ISAAC_VALIDATION=ON` 构建 `osv_export_bowl`。用系统 Python 和 NumPy、OpenCV、Pillow 运行 `tools/isaac_sim/bake_comparison.py <采集目录> <osv_export_bowl>`。采集目录包含 `calibration.json`，每个 `position-*` 子目录包含前、右、后、左四张 `fisheye-*.png`。再用 Isaac Sim 的 `python.sh` 执行 `tools/isaac_sim/render_comparison.py <采集目录> <原车与灯光USD> <新车模USD>`，输出同条件下的 2D 和 3D 前后对照。

## 项目来源

本项目基于 TinyAroundViewMonitor 开发，采用 Apache-2.0 许可证。 [上游项目](https://github.com/Jack-long1996/TinyAroundViewMonitor) · [许可证](LICENSE)
