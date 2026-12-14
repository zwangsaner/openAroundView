# 车型配置与投影缓存

每个车型用一个 `vehicle.json` 关联标定、车身外廓、采样网格、传感器和渲染资源。更换车型时创建新的处理会话，让相机投影、车辆运动和历史地图都从同一份配置开始。标定和外廓相同的车型可以共享磁盘投影缓存。车辆状态、历史图像和实时融合决策始终由当前会话管理。

## 试跑

在仓库根目录构建工具，需要 CMake、GLM 及 OpenCV 的 core、imgproc 和 imgcodecs。示例使用仓库中的 Tokyo Street 仿真采集，车身外廓和超声波位置只用于演示。

```sh
cmake -S . -B build/profiles -DCMAKE_BUILD_TYPE=Release \
  -DOSV_BUILD_AVM=OFF -DOSV_BUILD_AVM_TOOLS=ON
cmake --build build/profiles --target osv-avm-profile --parallel
tool=build/profiles/osv-avm-profile
profile=config/vehicles/demo-grid/vehicle.json
mkdir -p build/profiles/cache
OSV_PROJECTION_CACHE_DIR=build/profiles/cache "$tool" --check "$profile"

images=demos/cockpit/captures/tokyo-street/position-A
"$tool" --stitch "$profile" build/profiles/bird.png \
  "$images/fisheye-front.jpg" "$images/fisheye-right.jpg" \
  "$images/fisheye-back.jpg" "$images/fisheye-left.jpg"
ctest --test-dir build/profiles --output-on-failure -R avm_vehicle_profiles
```

[示例配置](../config/vehicles/demo-grid/vehicle.json)生成 320×400 的鸟瞰图，密度为每米 32 像素，场景网格为 80×100。PNG 的透明区域表示没有可用地面观测，包含车身及未覆盖区域。`--check` 检查已声明的文件能否读取、传感器和几何配置是否合法。有标定时还会构建投影并检查是否存在地面覆盖。没有标定的[原始模板](../config/avm-vehicle.example.json)只检查配置，打印 `cameras=0`。四路标定会按标定分辨率构建鸟瞰和近车投影。启用缓存时须提前创建目录。设备实际处理分辨率不同会重新建表。

## 增加车型

1. 复制示例目录，更新 `vehicle` 和 `guides`。车辆坐标原点位于前后保险杠中点的地面投影，X 向前、Y 向左、Z 向上。前悬、轴距、后悬的和等于车长。距离用米，角度字段 `yawDeg` 用度。
2. 将该车的 `calibration.json` 和[传感器文件](../config/vehicles/demo-grid/sensors.json)放入目录，调整 `files.calibration` 和 `files.sensors`。各路径相对于 `vehicle.json` 解析。超声波数组顺序与车端信号列对应。可沿用 `parking.sonar`，两处同时指定会报错。
3. 按需配置 `files.canMap`、`files.model` 和 `files.surface`。相机、车体占位或实际模型发生变化时，按[渲染映射生成流程](avm.md)重新生成匹配的碗面资源。鸟瞰掩码不会改变模型网格。对真实镜头逐列标定 `groundBottom`，用于剔除镜头拍到的车身。
4. 运行 `--check` 和 `--stitch`，核对相机顺序、车身边缘和盲区。在四路应用中用 `--vehicle-config` 指向该文件。Linux 座舱使用 `OSV_VEHICLE_CONFIG`。车机与板端应部署对应版本，切换时重新建立会话。

### 可选参数

未声明 `schemaVersion` 的既有配置按版本 1 读取。未知版本、非法范围、交叉多边形等会在建表之前报错。

| 字段 | 默认值 | 用途 |
| --- | --- | --- |
| `grid.width`、`grid.height` | 384、512 | 鸟瞰像素宽、高。每项为 4 的倍数，范围 4 到 2048。场景每 4×4 像素一格，总格数至多 65535 |
| `grid.pixelsPerMetre` | 38 | 每米像素数，范围 1 到 128。网格必须容纳整个车身 |
| `vehicle.outlineM` | 省略时使用矩形 | 3 到 64 个按边界排列的 `[前向米数, 左向米数]` 顶点，首尾自动闭合。外廓须位于长宽包围框内，包住车身中心 |
| `ground.nearSideM`、`ground.nearEndM` | 0.60、1.25 | 车身两侧和前后的双密度采样范围，裁剪到鸟瞰图内 |
| `ground.sideShadowM`、`ground.bumperShadowM` | 0.38、0.85 | 地面历史中容易受车影影响的区域，前后余量也参与历史老化计算 |
| `ground.mountInsetM` | 0.12 | 常规投影无覆盖时，近车补充采样允许的镜头内缩量 |
| `ground.edgeFeatherPx` | 24 | 镜头边缘的权重渐变宽度，以当前标定图像的像素为单位 |

矩形包围框继续用于保守射线判断、近车裁剪和三维碗面开口。多边形用于地面遮罩、历史回填及车底覆盖率。车道、运动、盲区、信号时效和曝光更新频率保留在 `algorithms`，泊车触发和超声波分级保留在 `parking`。

网格的物理宽高分别为宽高像素数除以每米像素数。缩小物理范围会减少远处车道的可用扫描行。界面相机的取景范围独立于分析网格。换车后应使用覆盖相同工况的数据验证车道、移动目标和地面历史。

### 冻结发布资源

在完成标定和资源导出后，给 `files` 添加 `"manifest": "manifest.json"`，再生成清单。修改任意文件后都需重新生成，包括修改 `vehicle.json` 的空白字符。

```sh
profile=vehicles/my-car/vehicle.json
dir=$(dirname "$profile")
"$tool" --manifest "$profile" > "$dir/manifest.json.new" &&
  mv "$dir/manifest.json.new" "$dir/manifest.json"
"$tool" --check "$profile"
```

清单版本 1 记录配置、标定、传感器、渲染表、模型及 CAN 映射的文件内容指纹，未配置项记作 `-`。普通加载会核对清单，命令行或回放提供的替代资源也须匹配。生成清单时跳过旧清单检查，便于更新。FNV-1a 64 位指纹适用于受信任本机的误配检测，不提供数字签名或来源认证。渲染器仍会单独检查资源内部的标定和模型匹配关系。

## 缓存复用与协议

| 配置变化 | 四路地面投影缓存 v2 |
| --- | --- |
| 车轮半径、保持车长不变的轴距或悬长调整、轨迹、超声波、历史阈值、显示主题 | 复用两份映射。车辆运动、轨迹等由新会话按新参数计算 |
| 只改近车外扩范围 | 鸟瞰映射复用。实际裁剪区域改变才更新近车映射 |
| 车长或宽度、车身外廓、采样密度、镜头可见域、标定、边缘权重或安装内缩 | 更新相关映射 |
| 输入尺寸、网格尺寸 | 按每张映射实际使用的图像尺寸和目标采样坐标判断 |

[投影键](../src/core/algorithm/projection/ProjectionCache.cpp)还包含 OpenCV 版本、插值精度和映射公式版本。默认网格、矩形车身和默认投影策略可导入 v1，成功后另存 v2。损坏、缺失或不匹配的表会重建。缓存目录只应由受信任进程写入，默认关闭，未自动淘汰。实时增益、接缝选择、遮挡变化和运动状态不写入缓存。传输配置不包含本机路径。

默认四路配置沿用既有协议字节。自定义网格、外廓或地面策略会追加有版本号的配置段，双方用同一网格解析结果。旧端遇到未知配置段会拒绝连接。公开 C++ 类型布局有变化，应用、适配器与核心库需要一起重编。

## 四路、六路和八路几何拼接

[SurroundProjector](../src/core/include/avm/SurroundProjector.h) 和 `--stitch` 使用环形相机顺序。四路缺省顺序为 `FRONT RIGHT BACK LEFT`。六路、八路必须在标定文件顶层显式列出 `cameraOrder`，与 `cameras` 的键一一对应。每项标定沿用相同的镜头参数格式，支持等距鱼眼和 MEI。六路顺序示例为 `["FRONT", "FRONT_RIGHT", "RIGHT", "BACK", "LEFT", "FRONT_LEFT"]`。首尾也是相邻镜头，请按实际安装位置排列。

```cpp
auto profile = avm::readVehicleConfig(path);
auto ring = avm::readCameraRing(profile.calibration);
avm::SurroundProjector projection(ring.cameras, profile.core.vehicle, inputSizes);
cv::Mat bird, mask;
// 每组同步曝光按 cameraOrder 传入 BGR8 图像。缺帧保留一个空 Mat 占位。
projection.render(images, bird, mask);
```

每条视频流创建一个投影器。若图像与标定尺寸相同可省略 `inputSizes`。其余输入只允许同宽高比缩放，在建表时按像素中心换算。对每个地面像素选择合计权重最高的一对相邻相机，只有一路有效时使用该路。缺帧或整幅过曝、全黑时重新选择可用来源。仅保留当前组合，不枚举全部相机故障组合。改变标定或输入尺寸时重建实例。

此入口输出几何鸟瞰和有效掩码。实时四路 `Processor` 另有曝光均衡、动态接缝、历史地图、估高及辅助检测。在线标定、车机多视图、板端协议与硬件编解码继续使用前右后左四路。给这些入口传入六路或八路标定会明确报错，避免静默丢弃相机。多路几何拼接单独在内存中建表。

## 测试位置

- [核心算法](../tests/avm/core_test.cpp)覆盖不同尺寸和密度、轮廓边界、低速和高速切换、非连续图像、相机缺帧和恢复。
- [缓存测试](../tests/avm/avm_test.cpp)核对损坏重建、无关参数复用和近车单独失效。
- [传输测试](../tests/avm/transport_test.cpp)核对既有报文字节、自定义配置、异常版本、工作线程错误传播和复用。
- [车型工具测试](../tests/avm/profile_test.py)覆盖四、六、八路合成标定、清单漂移、传感器冲突及 PNG 输出。实际六路、八路车辆仍需用各自的同步采集数据验收。
