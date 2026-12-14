# 环视核心的模块分工与状态管理

每辆车的每个采集会话创建一个 [`avm::Processor`](../src/core/include/avm/Processor.h)。由同一线程按曝光时间顺序送入四路图像和车身信号。核心使用标定几何、投影查找表、跨相机匹配和运动补偿，无需训练或加载深度学习模型。

## 如何定位代码

| 要改的行为 | 入口 | 需要保持的约束 |
| --- | --- | --- |
| 鱼眼模型和单路校正 | [Rig.h](../src/core/include/avm/Rig.h)、[CameraViews.h](../src/core/include/avm/CameraViews.h) | 单路视图由 `osv_avm_views` 提供。[Projection.h](../src/core/include/avm/Projection.h) 继续包含这两个头文件 |
| 建表、缓存和索引 | [ProjectionBuilder.cpp](../src/core/algorithm/projection/ProjectionBuilder.cpp)、[ProjectionPlan.h](../src/core/algorithm/projection/ProjectionPlan.h) | 每个视图一份计划。直接建表和读取磁盘缓存后都要建立行区间、采样对和 16 行分块索引。安装后只读，禁止通过浅拷贝的 `cv::Mat` 改写几何覆盖 |
| 设备绑定、重映射和融合 | [ProjectionExecutor.cpp](../src/core/algorithm/projection/ProjectionExecutor.cpp)、[ProjectionWorkspace.h](../src/core/algorithm/projection/ProjectionWorkspace.h) | 设备计划在后端所属线程绑定。视图复用自己的临时图。设备借出的图像只在本次执行中消费。保留 CPU 回退和输入输出重叠保护 |
| 增益、拼缝与供图选择 | [Panorama.cpp](../src/core/algorithm/projection/Panorama.cpp)、[ExposureBalance.cpp](../src/core/algorithm/projection/ExposureBalance.cpp)、[SeamSelection.cpp](../src/core/algorithm/projection/SeamSelection.cpp) | 鸟瞰、近车和碗面共享本次均衡的颜色表。故障相机只影响本次曝光。单独使用 `BlendMap::sample` 时可以提供自己的增益 |
| 高度、运动与车道 | [GroundEvidence.cpp](../src/core/algorithm/scene/GroundEvidence.cpp)、[MotionDetector.cpp](../src/core/algorithm/tracking/MotionDetector.cpp)、[LaneTracker.cpp](../src/core/algorithm/tracking/LaneTracker.cpp) | 各自保存跟踪所需的历史。运动检测仅通过 [SceneObservation](../src/core/algorithm/scene/GroundScene.h) 写入当前场景的运动信息 |
| 里程、地面历史与泊车 | [Odometry.cpp](../src/core/algorithm/tracking/Odometry.cpp)、[TerrainAtlas.cpp](../src/core/algorithm/history/TerrainAtlas.cpp)、[HistoryClock.cpp](../src/core/algorithm/history/HistoryClock.cpp)、[parking](../src/core/algorithm/parking/) | 里程与车轮转角、环形地图和停车显示时间各有独立的更新规则。按键边沿由泊车逻辑处理 |

## 一组曝光只提交一次

[帧计划](../src/core/algorithm/pipeline/FramePlan.h)根据输出图层和近车采样需求安排工作。[处理入口](../src/core/algorithm/pipeline/Processor.cpp)还会检查信号是否有效、是否有故障相机、是否需要运动或车道检测，再决定何时生成鸟瞰图。

- `process` 导出完整帧及诊断图。`processForDisplay` 同步返回所选显示图层。`publishForDisplay` 在图层就绪时同步调用回调，禁止在回调内重入同一处理器。即使回调抛出异常，本帧已推迟的观测仍会执行。
- `priorTerrain` 通过相同的运动预测计算下一次曝光的位姿，并用地图位姿和时钟的副本读取历史。可以对同一曝光多次预览。正式送帧时应使用配套的曝光时间和信号。
- `FrameResult` 的图像借用可复用缓冲。跨帧、换图或重置后还需要读取时，提前调用 `clone()`。
- 帧间调用 `exchangeProjection` 会释放旧输入、清除依赖旧投影的地图和跟踪记录，保留里程、轮角和泊车按键边沿。重新开始采集或回放时调用 `reset`，允许时间和帧号从头开始。

## 各模块分别管理状态

[在线标定](../src/core/algorithm/calibration/OnlineCalibration.cpp)分别记录估计阶段、证据模型和安装状态。[观测窗口](../src/core/algorithm/calibration/ObservationWindow.cpp)负责选择和保存证据，常规窗口用 5 组拟合、3 组独立复核。拟合阶段可以择优替换，复核保留首份完整证据。[地面估计](../src/core/algorithm/calibration/GroundEstimator.cpp)和[标线估计](../src/core/algorithm/calibration/MarkingEstimator.cpp)共用该窗口。[后台建图任务](../src/app/avm/CalibrationProjection.cpp)按候选版本匹配，验证通过后在帧间绑定设备并安装。具体门限见[标定流程](calibration_workflow.md)。

Linux 的 [LinuxSource](../src/runtime/LinuxSource.cpp) 处理文件回放和板端视频流。[BoardClient](../src/adapters/transport/BoardClient.cpp) 校验视频与同帧算法结果。[运行时](../src/runtime/Runtime.cpp) 只向 Flutter 发布配对的状态。连续 500 ms 没有更新时清除旧画面和告警，重连时重建会话。[传输协议](../src/adapters/transport/protocol/)按消息类型拆分，共享长度和越界检查。

座舱通过[底盘透明度规则](../src/rendering/avm/Underbody.h)控制历史图层的渐隐。[CameraRig](../src/runtime/CameraRig.h)负责手势和阻尼，只给渲染场景传递 [CameraPose](../src/rendering/avm/CameraPose.h) 的五个数值。该虚拟镜头与物理相机标定相互独立。

## 重建与验证

[车型配置](vehicle_profiles.md)把车身外廓、网格和地面策略传给会话。四路默认协议保持兼容，自定义网格等参数通过版本化配置段传递。请同步重编核心、适配器和链接这些类的应用。默认投影可导入 v1 缓存。独立构建核心需要 OpenCV 和 GLM。

四路软件 JPEG 编码使用[固定工作线程](../src/app/avm_service/CameraBatch.h)，发送线程处理其中一路。当前组的四路全部完成后才能释放输入或上报异常。硬件通道仍由原来的设备线程管理。Linux Flutter 纹理通知跟随 GTK 帧时钟。

```sh
cmake -S src/core -B build/core -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --parallel
ctest --test-dir build/core --output-on-failure
```

集成测试使用[完整工程构建](avm.md)，包含服务、协议、车机和渲染测试。本机要能使用回环套接字和图形会话。比较查找表或融合改动时，按[地面场景验证方法](ground_scene.md)分别检查直接建表、缓存命中、三种场景模式和异常曝光。将建表、首帧、稳态处理和端到端显示延迟分开统计。
