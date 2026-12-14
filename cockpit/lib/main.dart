import 'dart:async';
import 'dart:io';
import 'dart:math' as math;

import 'package:flutter/gestures.dart'
    show DeviceGestureSettings, PointerScrollEvent;
import 'package:flutter/services.dart';
import 'package:flutter_riverpod/flutter_riverpod.dart';
import 'package:material_ui/material_ui.dart';

import 'climate.dart';
import 'dashboard.dart';
import 'glass.dart';
import 'native.dart';
import 'parking.dart';
import 'symbols.dart';

void main() {
  WidgetsFlutterBinding.ensureInitialized();
  SystemChrome.setEnabledSystemUIMode(SystemUiMode.immersiveSticky);
  runApp(const ProviderScope(child: CockpitApp()));
}

ThemeData _cockpitTheme(Brightness brightness) {
  final dark = brightness == Brightness.dark;
  final primary = dark ? coolCyan : sapphire;
  return ThemeData(
    useMaterial3: true,
    brightness: brightness,
    colorScheme: ColorScheme.fromSeed(
      seedColor: primary,
      brightness: brightness,
    ).copyWith(primary: primary),
    scaffoldBackgroundColor: dark
        ? const Color(0xff111215)
        : const Color(0xfff3f4f6),
    fontFamilyFallback: const ['Noto Sans CJK SC', 'Noto Sans SC'],
    splashFactory: NoSplash.splashFactory,
    sliderTheme: SliderThemeData(
      trackHeight: 5,
      thumbShape: const RoundSliderThumbShape(
        enabledThumbRadius: 8,
        elevation: 3,
      ),
      overlayShape: const RoundSliderOverlayShape(overlayRadius: 16),
      activeTrackColor: primary,
      inactiveTrackColor: dark
          ? Colors.white.withValues(alpha: 0.16)
          : Colors.black.withValues(alpha: 0.10),
      thumbColor: dark ? Colors.white : const Color(0xff141518),
    ),
  );
}

class CockpitApp extends ConsumerWidget {
  const CockpitApp({super.key});

  @override
  Widget build(BuildContext context, WidgetRef ref) {
    final night = ref.watch(sessionProvider.select((v) => v.night));
    return MaterialApp(
      debugShowCheckedModeBanner: false,
      builder: (context, child) => MediaQuery.withClampedTextScaling(
        maxScaleFactor: 1.24,
        child: child!,
      ),
      theme: _cockpitTheme(night ? Brightness.dark : Brightness.light),
      home: const Cockpit(),
    );
  }
}

enum Tray { climate, recorder, settings }

class Cockpit extends ConsumerStatefulWidget {
  const Cockpit({super.key});
  @override
  ConsumerState<Cockpit> createState() => _CockpitState();
}

class _CockpitState extends ConsumerState<Cockpit>
    with SingleTickerProviderStateMixin {
  late final AnimationController drawer;
  Tray tray = Tray.climate;
  final climate = Climate();
  double baseScale = 1;
  double underbodyOpacity = .35;
  ViewMode lastAxle = ViewMode.frontWheels;
  String? gearBeforeTurn;
  (ViewMode, int) recorderOrigin = (ViewMode.home, 0);
  int paintFinish = 2;
  bool _appliedInitialFinish = false;
  Session get host => ref.read(sessionProvider.notifier);
  Timer? clock;

  @override
  void initState() {
    super.initState();
    drawer = AnimationController(
      vsync: this,
      duration: const Duration(milliseconds: 300),
    );
    clock = Timer.periodic(const Duration(seconds: 15), (_) => setState(() {}));
  }

  @override
  void dispose() {
    clock?.cancel();
    drawer.dispose();
    super.dispose();
  }

  void open(Tray t) {
    final v = ref.read(sessionProvider);
    if (v.priority) return;
    if (t == Tray.recorder && v.view != ViewMode.quad) {
      recorderOrigin = (v.view, v.side);
    }
    setState(() => tray = t);
    drawer.fling(velocity: 2.2);
  }

  void close() => drawer.fling(velocity: -2.2);

  void change(ViewMode mode, [int side = 0]) {
    if (!drawer.isDismissed) close();
    host.show(mode, side);
  }

  void returnFromRecorder() => change(recorderOrigin.$1, recorderOrigin.$2);

  Widget scene(Vehicle v) {
    final mayDrag = v.home || v.view == ViewMode.orbit;
    return GestureDetector(
      behavior: HitTestBehavior.opaque,
      onDoubleTap: mayDrag ? () => host.send(Command.reset) : null,
      onScaleStart: (_) => baseScale = v.scale,
      onScaleUpdate: !mayDrag
          ? null
          : (d) {
              if (d.pointerCount > 1) {
                host.send(Command.zoom, baseScale * d.scale);
              } else {
                host.send(
                  Command.drag,
                  -d.focalPointDelta.dx * .25,
                  d.focalPointDelta.dy * .21,
                );
              }
            },
      onScaleEnd: !mayDrag
          ? null
          : (d) => host.send(
              Command.inertia,
              -d.velocity.pixelsPerSecond.dx * .04,
            ),
      child: Listener(
        onPointerSignal: (e) {
          if (mayDrag && e is PointerScrollEvent) {
            host.send(Command.zoom, v.scale - e.scrollDelta.dy * .001);
          }
        },
        child: Stack(
          fit: StackFit.expand,
          children: [
            if (v.view == ViewMode.replay && v.playbackTexture >= 0)
              ClipRect(
                child: Transform.scale(
                  scale: v.side == 4 ? 1 : 2,
                  alignment: Alignment(
                    v.side.isEven ? -1 : 1,
                    v.side < 2 ? -1 : 1,
                  ),
                  child: Texture(textureId: v.playbackTexture),
                ),
              )
            else if (v.texture >= 0)
              Transform.flip(
                flipY: Platform.isLinux,
                child: Texture(textureId: v.texture),
              ),
            if (!v.ready || (!v.available && !v.home) || v.error.isNotEmpty)
              Center(
                child: Glass(
                  dense: true,
                  padding: const EdgeInsets.symmetric(
                    horizontal: 24,
                    vertical: 16,
                  ),
                  child: Row(
                    mainAxisSize: MainAxisSize.min,
                    children: [
                      Icon(
                        v.error.isNotEmpty
                            ? Icons.error_outline_rounded
                            : Icons.sensors_rounded,
                        size: 20,
                        color: v.error.isNotEmpty ? warning : context.hudCyan,
                      ),
                      const SizedBox(width: 10),
                      Text(
                        v.error.isNotEmpty
                            ? v.error
                            : v.available
                            ? '正在加载车辆场景'
                            : '正在连接环视服务',
                        textAlign: TextAlign.center,
                        style: TextStyle(
                          fontSize: 14,
                          fontWeight: FontWeight.w500,
                          color: context.primaryInk,
                        ),
                      ),
                    ],
                  ),
                ),
              ),
          ],
        ),
      ),
    );
  }

  // Keep the switch accessible before the first observation. During a
  // reversing manoeuvre the warning owns the header, so use the lower strip.
  Widget underbodyControl(Vehicle v) {
    return Row(
      mainAxisSize: MainAxisSize.min,
      children: [
        ActionKey(
          '透明底盘',
          v.canAdjustUnderbody
              ? () => host.send(
                  Command.opacity,
                  v.underbodyOn ? 1.0 : underbodyOpacity,
                )
              : null,
          glyph: const SymbolIcon(SymbolId.underbody, size: 16),
          active: v.canAdjustUnderbody && v.underbodyOn,
          compact: true,
        ),
        if (v.underbodyOn || v.history)
          Padding(
            padding: const EdgeInsets.symmetric(horizontal: 8),
            child: Text(
              v.underbodyStatus,
              style: const TextStyle(
                color: Colors.white,
                fontSize: 12,
                fontFeatures: [FontFeature.tabularFigures()],
              ),
            ),
          ),
      ],
    );
  }

  List<Widget> demoTurns(Vehicle v) => [
    for (final (label, signal, side, icon) in const [
      ('左转', 1, 3, Icons.turn_left_rounded),
      ('右转', 2, 1, Icons.turn_right_rounded),
    ])
      ActionKey(
        label,
        () {
          if (!v.turnAssist) {
            close();
            gearBeforeTurn = v.gear;
            host.send(Command.gear, 'D'.codeUnitAt(0));
          }
          host.send(Command.turn, signal);
        },
        icon: icon,
        compact: true,
        active: v.turnAssist && v.side == side,
      ),
  ];

  Widget assists(Vehicle v) => Strip(
    items: [
      if (v.priority) ...[
        if (v.turnAssist) ...[
          ActionKey(
            '${sides[v.side]}后方 3D',
            () => host.send(Command.turnCamera, 0),
            active: !v.turnCamera,
            compact: true,
          ),
          ActionKey(
            '${sides[v.side]}侧摄像头',
            () => host.send(Command.turnCamera, 1),
            active: v.turnCamera,
            compact: true,
          ),
        ] else
          Text(
            '鸟瞰 / ${sides[v.side]}视',
            style: const TextStyle(color: Colors.white, fontSize: 13),
          ),
        const Rule(height: 18),
      ],
      ActionKey(
        '轨迹线',
        () => host.send(Command.guides, v.guides ? 0 : 1),
        glyph: const SymbolIcon(SymbolId.guides, size: 16),
        active: v.guides,
        compact: true,
      ),
      if (v.supportsUnderbody) underbodyControl(v),
      if (v.priority && v.demo) ...[
        const Rule(height: 18),
        if (v.turnAssist)
          ...demoTurns(v)
        else if (v.alert)
          ActionKey(
            v.gear == 'R' ? '退出倒挡' : '倒挡',
            () => host.send(Command.gear, v.gear == 'R' ? 80 : 82),
            compact: true,
          )
        else
          ActionKey(
            '右侧预警',
            () => host.send(Command.obstacle, 1, .6),
            compact: true,
          ),
        ActionKey(
          '退出模拟',
          () {
            host.send(Command.turn);
            host.send(Command.obstacle);
            host.send(Command.gear, (gearBeforeTurn ?? 'P').codeUnitAt(0));
            gearBeforeTurn = null;
          },
          icon: Icons.close_rounded,
          compact: true,
        ),
      ],
    ],
  );

  Widget mediaControls(Vehicle v, bool compact) {
    if (v.view == ViewMode.quad) {
      return Strip(
        items: [
          ActionKey(
            recorderOrigin.$1 == ViewMode.home ? '返回主页' : '返回环视',
            returnFromRecorder,
            icon: Icons.arrow_back_rounded,
            compact: compact,
          ),
          const Rule(),
          const Text('四路监看'),
          if (v.canRecord)
            ActionKey(
              v.recording ? '停止录制' : '开始录制',
              () => host.send(Command.record, v.recording ? 0 : 1),
              color: warning,
              active: v.recording,
              compact: compact,
            ),
        ],
      );
    }

    String stamp(double s) =>
        '${s ~/ 60}:${(s.toInt() % 60).toString().padLeft(2, '0')}';
    return Strip(
      radius: 24,
      items: [
        ActionKey(
          '返回',
          returnFromRecorder,
          hideLabel: true,
          icon: Icons.arrow_back_rounded,
          compact: compact,
        ),
        ActionKey(
          v.playing ? '暂停' : '播放',
          () {
            if (v.position >= v.duration) host.send(Command.seek);
            host.send(Command.play, v.playing ? 0 : 1);
          },
          hideLabel: true,
          icon: v.playing ? Icons.pause_rounded : Icons.play_arrow_rounded,
          active: v.playing,
          compact: compact,
        ),
        Padding(
          padding: const EdgeInsets.symmetric(horizontal: 4),
          child: Text(
            stamp(v.position),
            style: const TextStyle(
              fontSize: 12.5,
              fontFeatures: [FontFeature.tabularFigures()],
            ),
          ),
        ),
        SizedBox(
          width: compact ? 140 : 230,
          child: Slider(
            value: v.position.clamp(0.0, v.duration),
            max: v.duration > 0 ? v.duration : 1,
            onChanged: (value) => host.send(Command.seek, value),
          ),
        ),
        Padding(
          padding: const EdgeInsets.symmetric(horizontal: 4),
          child: Text(
            stamp(v.duration),
            style: const TextStyle(
              fontSize: 12.5,
              color: Colors.white70,
              fontFeatures: [FontFeature.tabularFigures()],
            ),
          ),
        ),
        const Rule(),
        for (int i = 0; i < 5; i++)
          ActionKey(
            sides[i],
            () => host.show(ViewMode.replay, i),
            active: v.side == i,
            compact: compact,
          ),
      ],
    );
  }

  Widget settings(BuildContext context, Vehicle v) => Column(
    mainAxisSize: MainAxisSize.min,
    children: [
      Row(
        mainAxisSize: MainAxisSize.min,
        children: [
          Container(
            padding: const EdgeInsets.symmetric(horizontal: 12, vertical: 8),
            decoration: BoxDecoration(
              color: context.tileSurface,
              borderRadius: BorderRadius.circular(18),
              border: Border.all(color: context.tileBorder),
            ),
            child: Row(
              mainAxisSize: MainAxisSize.min,
              children: [
                ActionKey(
                  '轨迹线',
                  () => host.send(Command.guides, v.guides ? 0 : 1),
                  glyph: const SymbolIcon(SymbolId.guides, size: 18),
                  active: v.guides,
                ),
                const Rule(),
                SymbolIcon(
                  SymbolId.underbody,
                  size: 18,
                  color: v.underbodyOn && v.canAdjustUnderbody
                      ? context.hudCyan
                      : context.mutedInk,
                ),
                const SizedBox(width: 8),
                Text(
                  '透明底盘 · ${v.underbodyStatus}',
                  style: TextStyle(
                    fontSize: 13.5,
                    fontWeight: FontWeight.w600,
                    color: context.primaryInk,
                  ),
                ),
                SizedBox(
                  width: 190,
                  child: Slider(
                    value: v.opacity.clamp(0.0, 1.0),
                    onChanged: v.canAdjustUnderbody
                        ? (p) => host.send(Command.opacity, p)
                        : null,
                  ),
                ),
                Text(
                  '车身不透明度 ${(v.opacity * 100).round()}%',
                  style: TextStyle(
                    fontSize: 13,
                    color: context.secondaryInk,
                    fontFeatures: const [FontFeature.tabularFigures()],
                  ),
                ),
              ],
            ),
          ),
        ],
      ),
      const SizedBox(height: 12),
      Row(
        mainAxisSize: MainAxisSize.min,
        children: [
          if (v.demo) ...[
            Container(
              padding: const EdgeInsets.symmetric(horizontal: 12, vertical: 6),
              decoration: BoxDecoration(
                color: context.tileSurface,
                borderRadius: BorderRadius.circular(16),
                border: Border.all(color: context.tileBorder),
              ),
              child: Row(
                mainAxisSize: MainAxisSize.min,
                children: [
                  Text(
                    '模拟信号',
                    style: TextStyle(
                      fontSize: 12.5,
                      fontWeight: FontWeight.w600,
                      color: context.secondaryInk,
                    ),
                  ),
                  const SizedBox(width: 8),
                  ...demoTurns(v),
                  const Rule(height: 16),
                  ActionKey('倒挡', () {
                    close();
                    host.send(Command.gear, 82);
                  }, compact: true),
                  const SizedBox(width: 4),
                  ActionKey(
                    '前方障碍物',
                    () {
                      close();
                      host.send(Command.obstacle, 0, .6);
                    },
                    color: warning,
                    compact: true,
                  ),
                  ActionKey(
                    '右侧预警',
                    () {
                      close();
                      host.send(Command.obstacle, 1, .6);
                    },
                    color: warning,
                    compact: true,
                  ),
                ],
              ),
            ),
            const SizedBox(width: 10),
          ],
          ActionKey('复位视角', () {
            close();
            host.send(Command.reset);
          }, glyph: const SymbolIcon(SymbolId.reset, size: 18)),
        ],
      ),
      const SizedBox(height: 10),
      Text(
        '${v.features & 1 != 0 ? 'Filament PBR  ·  ' : ''}AVM  ·  ${v.steering.toStringAsFixed(1)}° 转向  ·  第 ${v.frame} 组',
        style: TextStyle(fontSize: 12, color: context.mutedInk),
      ),
    ],
  );

  Widget recorder(BuildContext context, Vehicle v) => Row(
    mainAxisSize: MainAxisSize.min,
    crossAxisAlignment: CrossAxisAlignment.center,
    children: [
      // Left DVR Control Card
      Container(
        height: 132,
        padding: const EdgeInsets.symmetric(horizontal: 16, vertical: 14),
        decoration: BoxDecoration(
          color: context.tileSurface,
          borderRadius: BorderRadius.circular(20),
          border: Border.all(
            color: v.recording
                ? warning.withValues(alpha: 0.5)
                : context.tileBorder,
          ),
        ),
        child: Column(
          mainAxisAlignment: MainAxisAlignment.center,
          mainAxisSize: MainAxisSize.min,
          children: [
            Row(
              mainAxisSize: MainAxisSize.min,
              children: [
                ActionKey(
                  v.recording ? '停止录制' : '开始录制',
                  v.canRecord
                      ? () => host.send(Command.record, v.recording ? 0 : 1)
                      : null,
                  color: warning,
                  active: v.recording,
                  outlined: true,
                  icon: v.recording
                      ? Icons.stop_rounded
                      : Icons.fiber_manual_record,
                  large: true,
                ),
                const SizedBox(width: 10),
                ActionKey(
                  '四路监看',
                  () => change(ViewMode.quad, v.side),
                  glyph: const SymbolIcon(SymbolId.quad, size: 20),
                  outlined: true,
                  large: true,
                ),
              ],
            ),
            const SizedBox(height: 12),
            Text(
              !v.canRecord
                  ? '当前输入未启用录像'
                  : v.demo
                  ? '录制演示图像  ·  未接入实车'
                  : '四路录制  ·  每段 60 秒',
              style: TextStyle(fontSize: 12.5, color: context.secondaryInk),
            ),
          ],
        ),
      ),
      const SizedBox(width: 14),

      // Right DVR Clip Gallery Card
      Container(
        width: 390,
        height: 132,
        padding: const EdgeInsets.all(14),
        decoration: BoxDecoration(
          color: context.tileSurface,
          borderRadius: BorderRadius.circular(20),
          border: Border.all(color: context.tileBorder),
        ),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.start,
          children: [
            Row(
              children: [
                SymbolIcon(SymbolId.recorder, size: 18, color: context.hudCyan),
                const SizedBox(width: 8),
                Text(
                  '录像回放库',
                  style: TextStyle(
                    fontSize: 13.5,
                    fontWeight: FontWeight.w600,
                    color: context.primaryInk,
                  ),
                ),
                const Spacer(),
                Container(
                  padding: const EdgeInsets.symmetric(
                    horizontal: 8,
                    vertical: 3,
                  ),
                  decoration: BoxDecoration(
                    color: context.selectedSurface,
                    borderRadius: BorderRadius.circular(999),
                  ),
                  child: Text(
                    '循环存储 · 正常',
                    style: TextStyle(
                      fontSize: 10.5,
                      fontWeight: FontWeight.w600,
                      color: context.secondaryInk,
                    ),
                  ),
                ),
                const SizedBox(width: 8),
                Text(
                  '${v.clips} 段',
                  style: TextStyle(fontSize: 12, color: context.mutedInk),
                ),
              ],
            ),
            const SizedBox(height: 10),
            Expanded(
              child: !v.parked
                  ? Center(
                      child: Container(
                        padding: const EdgeInsets.symmetric(
                          horizontal: 14,
                          vertical: 8,
                        ),
                        decoration: BoxDecoration(
                          color: warmAmber.withValues(alpha: 0.14),
                          borderRadius: BorderRadius.circular(12),
                          border: Border.all(
                            color: warmAmber.withValues(alpha: 0.36),
                          ),
                        ),
                        child: Text(
                          '请停车并切换至 P 挡后回放',
                          style: TextStyle(
                            fontSize: 13,
                            fontWeight: FontWeight.w600,
                            color: context.dark
                                ? warmAmber
                                : const Color(0xffb45309),
                          ),
                        ),
                      ),
                    )
                  : v.clips == 0
                  ? Center(
                      child: Row(
                        mainAxisSize: MainAxisSize.min,
                        children: [
                          Icon(
                            Icons.video_library_outlined,
                            size: 18,
                            color: context.mutedInk,
                          ),
                          const SizedBox(width: 8),
                          Text(
                            '暂无已完成的录像',
                            style: TextStyle(
                              fontSize: 13,
                              color: context.secondaryInk,
                            ),
                          ),
                        ],
                      ),
                    )
                  : ListView.separated(
                      scrollDirection: Axis.horizontal,
                      separatorBuilder: (_, _) => const SizedBox(width: 8),
                      itemCount: v.clips,
                      itemBuilder: (context, i) => ActionKey(
                        i == 0 ? '最新录像' : '录像 ${v.clips - i}',
                        v.recording
                            ? null
                            : () {
                                close();
                                host.send(Command.clip, i);
                              },
                        icon: Icons.play_circle_outline_rounded,
                      ),
                    ),
            ),
          ],
        ),
      ),
    ],
  );

  void endDrag(DragEndDetails d) {
    final dy = d.velocity.pixelsPerSecond.dy;
    if (dy < -220 || (dy < 220 && drawer.value > .4)) {
      drawer.fling(velocity: 2.2);
    } else {
      close();
    }
  }

  Widget panel(Vehicle v, Size size) {
    final dockOffset = v.home && size.height >= 540 ? 90.0 : 16.0;
    final height = math.min(340.0, size.height * .82);
    return AnimatedBuilder(
      animation: drawer,
      builder: (context, child) {
        if (drawer.isDismissed) return const SizedBox.shrink();
        final t = Curves.easeOutCubic.transform(drawer.value.clamp(0.0, 1.0));
        final scrimAlpha = context.dark ? 0.24 : 0.06;
        return Stack(
          fit: StackFit.expand,
          children: [
            GestureDetector(
              onTap: close,
              child: ColoredBox(
                color: Colors.black.withValues(alpha: t * scrimAlpha),
              ),
            ),
            Align(
              alignment: Alignment.bottomCenter,
              child: Opacity(
                opacity: t,
                child: Transform.translate(
                  offset: Offset(0, (height + dockOffset) * (1 - t) * 0.45),
                  child: Transform.scale(
                    scale: 0.96 + 0.04 * t,
                    alignment: Alignment.bottomCenter,
                    child: GestureDetector(
                      onVerticalDragUpdate: (d) =>
                          drawer.value -= d.delta.dy / height,
                      onVerticalDragEnd: endDrag,
                      child: Padding(
                        padding: EdgeInsets.only(bottom: dockOffset),
                        child: SizedBox(
                          width: math.min(size.width - 28, 860),
                          height: height - 12,
                          child: Glass(
                            radius: 28,
                            dense: true,
                            padding: const EdgeInsets.symmetric(
                              horizontal: 16,
                              vertical: 8,
                            ),
                            child: Column(
                              children: [
                                Container(
                                  height: 4,
                                  width: 42,
                                  margin: const EdgeInsets.only(
                                    top: 2,
                                    bottom: 6,
                                  ),
                                  decoration: BoxDecoration(
                                    color: context.line,
                                    borderRadius: BorderRadius.circular(4),
                                  ),
                                ),
                                Row(
                                  children: [
                                    Icon(
                                      switch (tray) {
                                        Tray.climate => Icons.air_rounded,
                                        Tray.recorder => Icons.videocam_rounded,
                                        Tray.settings => Icons.tune_rounded,
                                      },
                                      size: 19,
                                      color: context.hudCyan,
                                    ),
                                    const SizedBox(width: 8),
                                    Text(
                                      switch (tray) {
                                        Tray.climate => '双区空调  ·  模拟',
                                        Tray.recorder => '行车记录仪',
                                        Tray.settings => '环视设置',
                                      },
                                      style: TextStyle(
                                        fontSize: 16,
                                        fontWeight: FontWeight.w600,
                                        color: context.primaryInk,
                                      ),
                                    ),
                                    const Spacer(),
                                    ActionKey(
                                      '关闭',
                                      close,
                                      icon: Icons.close_rounded,
                                      hideLabel: true,
                                      compact: true,
                                    ),
                                  ],
                                ),
                                const SizedBox(height: 6),
                                Expanded(
                                  child: Center(
                                    child: FittedBox(
                                      fit: BoxFit.scaleDown,
                                      child: child,
                                    ),
                                  ),
                                ),
                              ],
                            ),
                          ),
                        ),
                      ),
                    ),
                  ),
                ),
              ),
            ),
          ],
        );
      },
      child: switch (tray) {
        Tray.climate => ClimatePanel(
          climate: climate,
          update: (update) => setState(update),
        ),
        Tray.settings => Builder(builder: (context) => settings(context, v)),
        Tray.recorder => Builder(builder: (context) => recorder(context, v)),
      },
    );
  }

  @override
  Widget build(BuildContext context) {
    final v = ref.watch(sessionProvider);
    ref.listen(sessionProvider, (old, next) {
      if (next.underbodyOn) underbodyOpacity = next.opacity;
      if (next.priority && old?.priority != true) drawer.value = 0;
      if (next.view.tab == ParkingTab.wheels) lastAxle = next.view;
      if (!_appliedInitialFinish && next.texture >= 0 && next.showroom) {
        _appliedInitialFinish = true;
        host.send(Command.finish, paintFinish);
      }
    });
    if (!_appliedInitialFinish && v.texture >= 0 && v.showroom) {
      _appliedInitialFinish = true;
      WidgetsBinding.instance.addPostFrameCallback((_) {
        if (mounted) host.send(Command.finish, paintFinish);
      });
    }
    final size = MediaQuery.sizeOf(context);
    final compact = size.height < 460 || size.width < 820;
    final edge = compact ? 10.0 : 24.0;
    final showLeftCard =
        v.home && v.ready && size.width >= 760 && size.height >= 390;
    void enterParking() => change(ViewMode.split, v.gear == 'D' ? 0 : 2);

    final overlayContent = Stack(
      fit: StackFit.expand,
      children: [
        if (!v.priority && v.view.tab != null)
          ParkingOverlay(v, host, compact: compact, lastAxle: lastAxle),
        SafeArea(
          child: Stack(
            fit: StackFit.expand,
            children: [
              // Minimalist Frosted-Glass Top Capsules
              Positioned(
                left: edge,
                right: edge,
                top: compact ? 6 : 16,
                height: compact ? 38 : 44,
                child: StatusBar(
                  v,
                  host,
                  settings: () => open(Tray.settings),
                  recorder: () => open(Tray.recorder),
                  onExit: () => change(ViewMode.home),
                  centerAction:
                      !v.priority &&
                          (v.supportsUnderbody || v.view == ViewMode.camera)
                      ? assists(v)
                      : null,
                ),
              ),

              // Single Airy Left Spatial Frosted-Glass Card
              if (showLeftCard)
                Positioned(
                  left: edge,
                  top: 72,
                  bottom: 92,
                  child: Align(
                    alignment: Alignment.centerLeft,
                    child: Instruments(
                      v,
                      enterParking,
                      paintFinish: paintFinish,
                      onPaintSelect: (index) {
                        setState(() => paintFinish = index);
                        host.send(Command.finish, index);
                      },
                      onReset: () => host.send(Command.reset),
                    ),
                  ),
                ),

              // Compact Reset Button Fallback
              if (v.home && !v.showroom)
                Positioned(
                  right: edge,
                  top: 0,
                  bottom: 0,
                  child: Center(
                    child: Strip(
                      items: [
                        ActionKey(
                          '复位视角',
                          () => host.send(Command.reset),
                          glyph: const SymbolIcon(SymbolId.reset, size: 19),
                          hideLabel: true,
                          compact: compact,
                        ),
                      ],
                    ),
                  ),
                ),

              // Centered Floating Full-Pill Frosted-Glass Dock (Home) or AVM View Switcher
              if (v.home)
                Positioned(
                  left: edge,
                  right: edge,
                  bottom: compact ? 6 : 18,
                  child: Center(
                    child: SizedBox(
                      height: compact ? 48 : 60,
                      width: math.min(size.width - edge * 2, 760),
                      child: HomeDock(
                        climate,
                        adjust: (driver, step) =>
                            setState(() => climate.adjust(driver, step)),
                        home: () => change(ViewMode.home),
                        parking: enterParking,
                        recorder: () => open(Tray.recorder),
                        ac: () => open(Tray.climate),
                        recording: v.recording,
                      ),
                    ),
                  ),
                )
              else if (v.priority || v.view.tab == null)
                Positioned(
                  left: edge,
                  right: edge,
                  bottom: compact ? 8 : 16,
                  child: Center(
                    child: v.priority ? assists(v) : mediaControls(v, compact),
                  ),
                ),
            ],
          ),
        ),
        if (!v.priority) panel(v, size),
      ],
    );

    return Scaffold(
      body: Stack(
        fit: StackFit.expand,
        children: [
          // Start a slow single-finger orbit after 6 logical pixels. Keep
          // system touch tolerances on the controls above the scene.
          MediaQuery(
            data: MediaQuery.of(context).copyWith(
              gestureSettings: const DeviceGestureSettings(touchSlop: 3),
            ),
            child: scene(v),
          ),
          if (v.home)
            overlayContent
          else
            Theme(data: _cockpitTheme(Brightness.dark), child: overlayContent),
        ],
      ),
    );
  }
}
