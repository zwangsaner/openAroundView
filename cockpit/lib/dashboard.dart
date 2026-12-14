import 'dart:math' as math;

import 'package:material_ui/material_ui.dart';

import 'climate.dart';
import 'glass.dart';
import 'native.dart';
import 'symbols.dart';

String _speed(Vehicle v) =>
    v.gear == '—' ? '—' : v.speed.abs().round().toString();

const carFinishes = [
  ('深海蓝', Color(0xff275296)),
  ('月光银', Color(0xffd2d9e4)),
  ('曜石黑', Color(0xff1e2128)),
  ('石榴红', Color(0xff9c1f36)),
];

/// Minimalist Monochrome Frosted-Glass Top Bar:
/// Left capsule: PRND tactile gear circles + live speed (in AVM) + source switch.
/// Center: Open studio sky (shows priority/underbody capsule only when active).
/// Right capsule: Ambient temperature + Day/Night + Settings + Tabular Clock.
class StatusBar extends StatelessWidget {
  const StatusBar(
    this.v,
    this.host, {
    super.key,
    required this.settings,
    required this.recorder,
    this.onExit,
    this.centerAction,
  });

  final Vehicle v;
  final Session host;
  final VoidCallback settings, recorder;
  final VoidCallback? onExit;
  final Widget? centerAction;

  Widget _source(BuildContext context, bool compact) {
    final text = switch (v.source) {
      Source.demo => '采样 ${v.capture == 0 ? 'A' : 'B'}',
      Source.connecting => '连接中',
      Source.stream => v.features & 8 != 0 ? 'NVDEC' : '实时流',
      Source.offline => '流中断',
      Source.file => '录像回放',
    };
    final switchable = v.demo && !v.priority;
    return Touch(
      switchable ? '$text，点击切换采样' : text,
      switchable ? () => host.send(Command.capture, 1 - v.capture) : null,
      radius: 999,
      Padding(
        padding: EdgeInsets.symmetric(
          horizontal: compact ? 6 : 10,
          vertical: 4,
        ),
        child: Row(
          mainAxisSize: MainAxisSize.min,
          children: [
            Container(
              width: 6,
              height: 6,
              decoration: BoxDecoration(
                shape: BoxShape.circle,
                color: v.available ? context.primaryInk : warning,
              ),
            ),
            const SizedBox(width: 6),
            Text(
              text,
              style: TextStyle(
                fontSize: compact ? 11.5 : 12.5,
                fontWeight: FontWeight.w500,
                color: context.secondaryInk,
              ),
            ),
          ],
        ),
      ),
    );
  }

  @override
  Widget build(BuildContext context) {
    final now = DateTime.now();
    String digits(int n) => n.toString().padLeft(2, '0');
    final size = MediaQuery.sizeOf(context);
    final compact = size.shortestSide < 500 || size.width < 820;
    final gears = compact && !v.home
        ? [v.gear]
        : ['P', 'R', 'N', 'D', if (v.gear == '—') '—'];

    final title = v.alert
        ? '${v.gear == 'R' ? '倒车 · ' : ''}障碍物预警  ${v.distance > 0 ? '${v.distance.toStringAsFixed(2)} m' : '请注意周围'}'
        : v.gear == 'R'
        ? '倒车 · 后方影像'
        : v.turnAssist
        ? '转向辅助 · ${v.side == 3 ? '左' : '右'}侧影像'
        : v.view == ViewMode.replay
        ? '驻车录像回放'
        : null;

    return Row(
      children: [
        // Left Frosted Glass Capsule
        Expanded(
          flex: 4,
          child: Align(
            alignment: Alignment.centerLeft,
            child: FittedBox(
              fit: BoxFit.scaleDown,
              alignment: Alignment.centerLeft,
              child: Row(
                mainAxisSize: MainAxisSize.min,
                children: [
                  Glass(
                    radius: 999,
                    padding: const EdgeInsets.symmetric(
                      horizontal: 6,
                      vertical: 4,
                    ),
                    child: Row(
                      mainAxisSize: MainAxisSize.min,
                      children: [
                        if (onExit != null && !v.home) ...[
                          // Keep the gear targets in place when the camera is locked.
                          Touch(
                            v.priority ? '自动视图锁定' : '退出环视',
                            v.priority ? null : onExit,
                            radius: 999,
                            SizedBox(
                              width: compact ? 28 : 30,
                              height: compact ? 28 : 30,
                              child: Icon(
                                v.priority
                                    ? Icons.lock_outline_rounded
                                    : Icons.close_rounded,
                                size: compact ? 16 : 18,
                                color: v.priority
                                    ? context.secondaryInk
                                    : context.primaryInk,
                              ),
                            ),
                          ),
                          const Rule(height: 16),
                        ],
                        for (final g in gears)
                          _GearCircle(
                            g,
                            selected: g == v.gear,
                            alert: v.alert && g == v.gear,
                            compact: compact,
                            onTap: v.demo && !compact && g != '—'
                                ? () => host.send(Command.gear, g.codeUnitAt(0))
                                : null,
                          ),
                        if (!v.home) ...[
                          const Rule(height: 16),
                          Padding(
                            padding: const EdgeInsets.only(right: 6),
                            child: Text(
                              '${_speed(v)} km/h',
                              style: TextStyle(
                                fontSize: compact ? 13.5 : 15,
                                fontWeight: FontWeight.w600,
                                color: context.primaryInk,
                                fontFeatures: const [
                                  FontFeature.tabularFigures(),
                                ],
                              ),
                            ),
                          ),
                        ],
                        if (!compact && title == null) ...[
                          const Rule(height: 16),
                          _source(context, compact),
                        ],
                      ],
                    ),
                  ),
                  if (v.recording) ...[
                    const SizedBox(width: 8),
                    Glass(
                      radius: 999,
                      padding: const EdgeInsets.symmetric(
                        horizontal: 10,
                        vertical: 6,
                      ),
                      child: const Row(
                        mainAxisSize: MainAxisSize.min,
                        children: [
                          Icon(
                            Icons.fiber_manual_record,
                            color: warning,
                            size: 11,
                          ),
                          SizedBox(width: 4),
                          Text(
                            'REC',
                            style: TextStyle(
                              fontSize: 11,
                              fontWeight: FontWeight.w700,
                              color: warning,
                            ),
                          ),
                        ],
                      ),
                    ),
                  ],
                ],
              ),
            ),
          ),
        ),

        // Center Priority / Underbody Capsule (only rendered when needed)
        if (title != null)
          Expanded(
            flex: 4,
            child: FittedBox(
              fit: BoxFit.scaleDown,
              child: Glass(
                radius: 999,
                alert: v.alert,
                dense: true,
                padding: EdgeInsets.symmetric(
                  horizontal: compact ? 14 : 20,
                  vertical: compact ? 6 : 9,
                ),
                child: Row(
                  mainAxisSize: MainAxisSize.min,
                  children: [
                    Icon(
                      v.alert
                          ? Icons.warning_amber_rounded
                          : v.turnAssist
                          ? (v.side == 3
                                ? Icons.turn_left_rounded
                                : Icons.turn_right_rounded)
                          : v.priority
                          ? Icons.sensors_rounded
                          : Icons.play_circle_outline_rounded,
                      color: v.alert
                          ? Colors.white
                          : v.turnAssist
                          ? const Color(0xff56e39e)
                          : context.primaryInk,
                      size: 18,
                    ),
                    const SizedBox(width: 8),
                    Text(
                      title,
                      style: TextStyle(
                        fontSize: compact ? 12.5 : 14,
                        fontWeight: FontWeight.w600,
                        color: v.alert ? Colors.white : context.primaryInk,
                      ),
                    ),
                  ],
                ),
              ),
            ),
          )
        else if (centerAction != null)
          Flexible(flex: 4, child: Center(child: centerAction!)),

        // Right Frosted Glass Capsule
        Expanded(
          flex: 4,
          child: Align(
            alignment: Alignment.centerRight,
            child: FittedBox(
              fit: BoxFit.scaleDown,
              alignment: Alignment.centerRight,
              child: Glass(
                radius: 999,
                padding: const EdgeInsets.symmetric(horizontal: 8, vertical: 4),
                child: Row(
                  mainAxisSize: MainAxisSize.min,
                  children: [
                    if (!compact && v.home) ...[
                      Padding(
                        padding: const EdgeInsets.only(left: 6, right: 4),
                        child: Text(
                          '25°C',
                          style: TextStyle(
                            fontSize: 13,
                            fontWeight: FontWeight.w600,
                            color: context.secondaryInk,
                            fontFeatures: const [FontFeature.tabularFigures()],
                          ),
                        ),
                      ),
                      const Rule(height: 16),
                    ],
                    if (!v.priority && v.view != ViewMode.replay) ...[
                      if (v.home)
                        Touch(
                          '日夜模式',
                          () => host.send(Command.theme, v.night ? 0 : 1),
                          radius: 999,
                          SizedBox(
                            width: compact ? 30 : 32,
                            height: compact ? 28 : 30,
                            child: Icon(
                              v.night
                                  ? Icons.light_mode_outlined
                                  : Icons.dark_mode_outlined,
                              size: compact ? 16 : 17,
                              color: context.primaryInk,
                            ),
                          ),
                        )
                      else
                        ActionKey(
                          '记录仪',
                          recorder,
                          glyph: const SymbolIcon(SymbolId.recorder, size: 17),
                          hideLabel: compact,
                          compact: true,
                        ),
                      Touch(
                        '设置',
                        settings,
                        radius: 999,
                        SizedBox(
                          width: compact ? 30 : 32,
                          height: compact ? 28 : 30,
                          child: Center(
                            child: SymbolIcon(
                              SymbolId.settings,
                              size: compact ? 16 : 17,
                              color: context.primaryInk,
                            ),
                          ),
                        ),
                      ),
                      const Rule(height: 16),
                    ],
                    Padding(
                      padding: EdgeInsets.symmetric(
                        horizontal: compact ? 6 : 8,
                      ),
                      child: Text(
                        '${digits(now.hour)}:${digits(now.minute)}',
                        style: TextStyle(
                          fontSize: compact ? 14 : 15,
                          fontWeight: FontWeight.w600,
                          color: context.primaryInk,
                          fontFeatures: const [FontFeature.tabularFigures()],
                        ),
                      ),
                    ),
                  ],
                ),
              ),
            ),
          ),
        ),
      ],
    );
  }
}

class _GearCircle extends StatelessWidget {
  const _GearCircle(
    this.text, {
    required this.selected,
    required this.alert,
    required this.compact,
    this.onTap,
  });

  final String text;
  final bool selected, alert, compact;
  final VoidCallback? onTap;

  @override
  Widget build(BuildContext context) {
    final bg = !selected
        ? Colors.transparent
        : (alert || text == 'R' ? warning : context.accent);
    final fg = !selected
        ? context.mutedInk
        : (alert || text == 'R'
              ? Colors.white
              : (context.dark ? ink : Colors.white));
    final box = AnimatedContainer(
      duration: const Duration(milliseconds: 160),
      width: compact ? 26 : 29,
      height: compact ? 26 : 29,
      alignment: Alignment.center,
      decoration: BoxDecoration(shape: BoxShape.circle, color: bg),
      child: Text(
        text,
        style: TextStyle(
          fontSize: compact ? 12.5 : 13.5,
          fontWeight: selected ? FontWeight.w700 : FontWeight.w500,
          color: fg,
        ),
      ),
    );
    return onTap != null ? Touch('切换挡位 $text', onTap, radius: 999, box) : box;
  }
}

/// Single Minimalist Left Spatial Glass Card:
/// Translucent frosted glass housing geometric speed, hairline circular range gauge,
/// 4 tactile metallic paint spheres, and one crisp hairline-outlined parking CTA.
class Instruments extends StatelessWidget {
  const Instruments(
    this.v,
    this.parking, {
    super.key,
    this.paintFinish = 2,
    this.onPaintSelect,
    this.onReset,
  });

  final Vehicle v;
  final VoidCallback parking;
  final int paintFinish;
  final ValueChanged<int>? onPaintSelect;
  final VoidCallback? onReset;

  @override
  Widget build(BuildContext context) {
    final finishIdx = paintFinish.clamp(0, carFinishes.length - 1);
    return FittedBox(
      fit: BoxFit.scaleDown,
      alignment: Alignment.centerLeft,
      child: Glass(
        radius: 28,
        padding: const EdgeInsets.fromLTRB(20, 18, 20, 18),
        child: SizedBox(
          width: 236,
          child: Column(
            mainAxisSize: MainAxisSize.min,
            crossAxisAlignment: CrossAxisAlignment.start,
            children: [
              // Brand & Minimalist Status Pill
              Row(
                children: [
                  SymbolIcon(
                    SymbolId.wordmark,
                    size: 15,
                    color: context.primaryInk,
                  ),
                  const Spacer(),
                  Container(
                    padding: const EdgeInsets.symmetric(
                      horizontal: 9,
                      vertical: 3.5,
                    ),
                    decoration: BoxDecoration(
                      color: context.accent,
                      borderRadius: BorderRadius.circular(999),
                    ),
                    child: Text(
                      v.gear == 'D' ? '行驶中' : '驻车待命',
                      style: TextStyle(
                        fontSize: 10.5,
                        fontWeight: FontWeight.w600,
                        color: context.dark ? ink : Colors.white,
                      ),
                    ),
                  ),
                ],
              ),
              const SizedBox(height: 18),

              // Speed & Hairline Range Circle Row
              Row(
                crossAxisAlignment: CrossAxisAlignment.center,
                children: [
                  Expanded(
                    child: FittedBox(
                      fit: BoxFit.scaleDown,
                      alignment: Alignment.centerLeft,
                      child: Row(
                        crossAxisAlignment: CrossAxisAlignment.baseline,
                        textBaseline: TextBaseline.alphabetic,
                        children: [
                          Text(
                            _speed(v),
                            style: TextStyle(
                              height: 0.95,
                              fontSize: 66,
                              fontWeight: FontWeight.w300,
                              letterSpacing: -2.5,
                              color: context.primaryInk,
                              fontFeatures: const [
                                FontFeature.tabularFigures(),
                              ],
                            ),
                          ),
                          const SizedBox(width: 6),
                          Text(
                            'km/h',
                            style: TextStyle(
                              fontSize: 13,
                              fontWeight: FontWeight.w500,
                              color: context.secondaryInk,
                            ),
                          ),
                        ],
                      ),
                    ),
                  ),
                  const SizedBox(width: 8),
                  HairlineCircle(
                    size: 50,
                    child: Column(
                      mainAxisSize: MainAxisSize.min,
                      children: [
                        Icon(
                          Icons.bolt_rounded,
                          size: 11,
                          color: context.primaryInk,
                        ),
                        Text(
                          '562',
                          style: TextStyle(
                            fontSize: 13.5,
                            height: 1.05,
                            fontWeight: FontWeight.w700,
                            color: context.primaryInk,
                            fontFeatures: const [FontFeature.tabularFigures()],
                          ),
                        ),
                        Text(
                          'km',
                          style: TextStyle(
                            fontSize: 8.5,
                            height: 1.0,
                            color: context.secondaryInk,
                          ),
                        ),
                      ],
                    ),
                  ),
                ],
              ),
              const SizedBox(height: 14),

              // Minimalist Monochrome Battery Progress Line
              Row(
                children: [
                  Text(
                    '电量 84%',
                    style: TextStyle(
                      fontSize: 11,
                      fontWeight: FontWeight.w500,
                      color: context.secondaryInk,
                    ),
                  ),
                  const Spacer(),
                  Text(
                    'CLTC',
                    style: TextStyle(fontSize: 10.5, color: context.mutedInk),
                  ),
                ],
              ),
              const SizedBox(height: 6),
              ClipRRect(
                borderRadius: BorderRadius.circular(2),
                child: SizedBox(
                  height: 3,
                  child: Stack(
                    fit: StackFit.expand,
                    children: [
                      ColoredBox(color: context.line),
                      FractionallySizedBox(
                        alignment: Alignment.centerLeft,
                        widthFactor: 0.84,
                        child: ColoredBox(color: context.primaryInk),
                      ),
                    ],
                  ),
                ),
              ),

              // Tactile Metallic Exterior Swatches
              if (v.showroom && onPaintSelect != null) ...[
                const SizedBox(height: 18),
                Container(height: 1, color: context.line),
                const SizedBox(height: 14),
                Row(
                  children: [
                    Expanded(
                      child: Text(
                        carFinishes[finishIdx].$1,
                        maxLines: 1,
                        overflow: TextOverflow.ellipsis,
                        style: TextStyle(
                          fontSize: 12,
                          fontWeight: FontWeight.w600,
                          color: context.secondaryInk,
                        ),
                      ),
                    ),
                    for (var i = 0; i < carFinishes.length; i++)
                      Touch(
                        carFinishes[i].$1,
                        () => onPaintSelect!(i),
                        selected: finishIdx == i,
                        radius: 999,
                        Padding(
                          padding: const EdgeInsets.symmetric(horizontal: 3),
                          child: AnimatedContainer(
                            duration: const Duration(milliseconds: 180),
                            width: 24,
                            height: 24,
                            padding: const EdgeInsets.all(2),
                            decoration: BoxDecoration(
                              shape: BoxShape.circle,
                              border: Border.all(
                                color: finishIdx == i
                                    ? context.primaryInk
                                    : Colors.transparent,
                                width: 1.4,
                              ),
                            ),
                            child: DecoratedBox(
                              decoration: BoxDecoration(
                                shape: BoxShape.circle,
                                border: Border.all(
                                  color: Colors.white.withValues(alpha: 0.45),
                                  width: 0.7,
                                ),
                                gradient: LinearGradient(
                                  begin: Alignment.topLeft,
                                  end: Alignment.bottomRight,
                                  colors: [
                                    Color.lerp(
                                      carFinishes[i].$2,
                                      Colors.white,
                                      .65,
                                    )!,
                                    carFinishes[i].$2,
                                    Color.lerp(
                                      carFinishes[i].$2,
                                      Colors.black,
                                      .45,
                                    )!,
                                  ],
                                ),
                              ),
                            ),
                          ),
                        ),
                      ),
                    if (onReset != null) ...[
                      const SizedBox(width: 4),
                      Touch(
                        '复位视角',
                        onReset,
                        radius: 999,
                        SizedBox(
                          width: 26,
                          height: 26,
                          child: Center(
                            child: SymbolIcon(
                              SymbolId.reset,
                              size: 15,
                              color: context.secondaryInk,
                            ),
                          ),
                        ),
                      ),
                    ],
                  ],
                ),
              ],

              const SizedBox(height: 16),

              // Signature Hairline-Outlined Primary Parking Capsule
              Touch(
                '智能全景泊车',
                parking,
                radius: 999,
                Container(
                  height: 42,
                  alignment: Alignment.center,
                  decoration: BoxDecoration(
                    color: context.tileSurface,
                    borderRadius: BorderRadius.circular(999),
                    border: Border.all(color: context.hairline, width: 1.15),
                  ),
                  child: Row(
                    mainAxisSize: MainAxisSize.min,
                    children: [
                      SymbolIcon(
                        SymbolId.surround,
                        size: 17,
                        color: context.primaryInk,
                      ),
                      const SizedBox(width: 8),
                      Text(
                        '智能全景泊车',
                        style: TextStyle(
                          fontSize: 13,
                          fontWeight: FontWeight.w600,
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
      ),
    );
  }
}

/// Floating Full-Pill Frosted-Glass Bottom Dock (`visionOS` spatial glass + monochrome active pill).
class HomeDock extends StatelessWidget {
  const HomeDock(
    this.climate, {
    super.key,
    required this.adjust,
    required this.home,
    required this.parking,
    required this.recorder,
    required this.ac,
    required this.recording,
  });

  final Climate climate;
  final VoidCallback home, parking, recorder, ac;
  final void Function(bool driver, double step) adjust;
  final bool recording;

  Widget _zone(BuildContext context, bool driver, bool small) {
    final value = driver ? climate.left : climate.right;
    final text = climate.power ? '${value.toStringAsFixed(1)}°' : 'OFF';
    final side = driver ? '主驾' : '副驾';

    Widget step(bool up) => Touch(
      '$side ${up ? '升温' : '降温'}',
      () => adjust(driver, up ? .5 : -.5),
      radius: 999,
      SizedBox(
        width: small ? 28 : 34,
        height: small ? 34 : 40,
        child: Icon(
          up ? Icons.add_rounded : Icons.remove_rounded,
          size: small ? 17 : 19,
          color: context.secondaryInk,
        ),
      ),
    );

    return Row(
      mainAxisAlignment: MainAxisAlignment.center,
      children: [
        step(false),
        Flexible(
          child: Touch(
            '$side $text',
            ac,
            radius: 12,
            SizedBox(
              width: small ? 54 : 68,
              height: small ? 36 : 42,
              child: Center(
                child: FittedBox(
                  fit: BoxFit.scaleDown,
                  child: Text(
                    text,
                    style: TextStyle(
                      fontSize: small ? 16 : 19.5,
                      fontWeight: FontWeight.w600,
                      color: climate.power
                          ? context.primaryInk
                          : context.mutedInk,
                      fontFeatures: const [FontFeature.tabularFigures()],
                    ),
                  ),
                ),
              ),
            ),
          ),
        ),
        step(true),
      ],
    );
  }

  @override
  Widget build(BuildContext context) => LayoutBuilder(
    builder: (context, box) {
      final small = box.maxWidth < 720 || box.maxHeight < 56;
      final space = math.min(box.maxWidth * .02, 16.0);

      Widget tab(
        SymbolId icon,
        String label,
        VoidCallback action, {
        bool active = false,
      }) {
        final fg = active
            ? (context.dark ? ink : Colors.white)
            : context.primaryInk;
        return Expanded(
          flex: 2,
          child: Touch(
            label,
            action,
            selected: active,
            radius: 999,
            AnimatedContainer(
              duration: const Duration(milliseconds: 180),
              padding: EdgeInsets.symmetric(vertical: small ? 4 : 6),
              decoration: BoxDecoration(
                borderRadius: BorderRadius.circular(999),
                color: active ? context.accent : Colors.transparent,
              ),
              child: FittedBox(
                fit: BoxFit.scaleDown,
                child: Row(
                  mainAxisSize: MainAxisSize.min,
                  children: [
                    Badge(
                      isLabelVisible: recording && icon == SymbolId.recorder,
                      backgroundColor: warning,
                      child: SymbolIcon(icon, size: small ? 17 : 18, color: fg),
                    ),
                    const SizedBox(width: 6),
                    Text(
                      label,
                      style: TextStyle(
                        color: fg,
                        fontWeight: active ? FontWeight.w600 : FontWeight.w500,
                        fontSize: small ? 11.5 : 13,
                      ),
                    ),
                  ],
                ),
              ),
            ),
          ),
        );
      }

      return Glass(
        radius: 999,
        padding: EdgeInsets.symmetric(
          horizontal: space,
          vertical: small ? 5 : 7,
        ),
        child: Row(
          children: [
            Expanded(flex: 3, child: _zone(context, true, small)),
            Rule(height: small ? 18 : 24),
            SizedBox(width: space * 0.5),
            tab(SymbolId.home, '主页', home, active: true),
            const SizedBox(width: 4),
            tab(SymbolId.surround, '环视', parking),
            const SizedBox(width: 4),
            tab(SymbolId.recorder, '记录仪', recorder),
            const SizedBox(width: 4),
            tab(SymbolId.fan, '空调', ac),
            SizedBox(width: space * 0.5),
            Rule(height: small ? 18 : 24),
            Expanded(flex: 3, child: _zone(context, false, small)),
          ],
        ),
      );
    },
  );
}
