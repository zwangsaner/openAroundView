# OpenSurroundView 座舱

Flutter 前端使用同一份 [C ABI](../src/bindings/osv_api.h)。Linux 通过 FlTextureGL 合成渲染结果，Android 通过 SurfaceProducer 接入 EGL。

[座舱截图与操作说明](../README.md#座舱展示) · [左右转辅助](../README.md#左右转辅助) · [泊车与透明底盘](../README.md#泊车与透明底盘)

请在仓库根目录按 [座舱 2.0 的构建与验证步骤](../docs/cockpit-v2.md) 准备 SDK 和资源，再运行以下命令。

```bash
tools/cockpit/build.sh linux
cockpit/build/linux/x64/release/bundle/osv_cockpit
tools/cockpit/build.sh android
tools/cockpit/build.sh check
```

- `lib/native.dart` 维护 FFI 数据布局、状态订阅和命令。改动布局时需同时更新 C 头文件、ABI 版本和测试。
- `lib/main.dart` 负责主页、手势、辅助开关与记录仪。双区空调仅在本地模拟。
- `lib/parking.dart` 将原生视图映射到泊车、3D 环视和车轮三个入口。点分屏左窗放大鸟瞰，点右窗放大单路。四路监看在记录仪里。
- [ParkingOverride](../src/runtime/ParkingOverride.h) 按倒挡、障碍物预警、转向辅助的先后顺序切换分屏。最后一个信号解除后恢复手动选择，已中断的回放不会自动续播。
- 在「设置」的「模拟信号」里点「左转」或「右转」，可查看鸟瞰和同侧后方 3D 分屏。底栏支持换侧、切换到同侧摄像头和退出模拟。[左右转触发条件](../docs/cockpit-v2.md#左右转辅助)
- `linux/runner/osv_texture.cc` 负责 EGL 共享上下文、纹理注册和同步。
- `android/app/src/main/kotlin/org/opensurroundview/osv_cockpit/` 管理 Android Surface、媒体编码和播放。

Linux 直接启动会载入演示采样。点击顶部采样胶囊可切换 A 和 B，点击座舱底部的「环视」可打开泊车视图。Android 安装包使用测试签名，当前使用内置数据，尚未接入板端实时流。
