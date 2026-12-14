import 'dart:math' as math;

import 'package:material_ui/material_ui.dart';

import 'glass.dart';
import 'native.dart';
import 'symbols.dart';

const sides = ['前', '右', '后', '左', '四路'];

enum ParkingTab { park, orbit, wheels }

// Keep the transport modes intact. The selected tab and its local controls
// always follow the frame published by the runtime, including automatic views.
extension ParkingView on ViewMode {
  ParkingTab? get tab => switch (this) {
    ViewMode.split ||
    ViewMode.bird ||
    ViewMode.camera ||
    ViewMode.wide ||
    ViewMode.raw => ParkingTab.park,
    ViewMode.orbit => ParkingTab.orbit,
    ViewMode.frontWheels || ViewMode.rearWheels => ParkingTab.wheels,
    ViewMode.home || ViewMode.quad || ViewMode.replay => null,
  };

  bool get single =>
      this == ViewMode.camera || this == ViewMode.wide || this == ViewMode.raw;
}

class ParkingOverlay extends StatelessWidget {
  const ParkingOverlay(
    this.v,
    this.host, {
    super.key,
    required this.compact,
    required this.lastAxle,
  });

  final Vehicle v;
  final Session host;
  final bool compact;
  final ViewMode lastAxle;

  void show(ViewMode view) => host.show(view, v.side);

  Widget tabs() => Strip(
    items: [
      for (final (tab, name, icon, mode) in [
        (ParkingTab.park, '泊车', SymbolId.split, ViewMode.split),
        (ParkingTab.orbit, '3D 环视', SymbolId.surround, ViewMode.orbit),
        (ParkingTab.wheels, '车轮', SymbolId.wheel, lastAxle),
      ])
        ActionKey(
          name,
          () => show(mode),
          glyph: SymbolIcon(icon, size: compact ? 16 : 19),
          active: v.view.tab == tab,
          large: true,
          compact: compact,
        ),
    ],
  );

  Widget detailControls() => Strip(
    items: [
      ActionKey(
        '回到分屏',
        () => show(ViewMode.split),
        icon: Icons.fullscreen_exit_rounded,
        compact: compact,
      ),
      if (v.view.single) ...[
        const Rule(),
        for (var side = 0; side < 4; side++)
          ActionKey(
            sides[side],
            () => host.show(v.view, side),
            active: v.side == side,
            compact: compact,
          ),
        const Rule(),
        for (final (mode, name) in [
          (ViewMode.camera, '校正'),
          (ViewMode.wide, '广角'),
          (ViewMode.raw, '原图'),
        ])
          ActionKey(
            name,
            () => show(mode),
            active: v.view == mode,
            compact: compact,
          ),
      ],
    ],
  );

  Widget wheels() {
    final front = v.view == ViewMode.frontWheels;
    final axle = front ? '前轮' : '后轮';
    final visible = v.ready && v.available && v.error.isEmpty;
    Widget label(String side) =>
        Expanded(child: Center(child: visible ? _Label('$side$axle') : null));
    return Row(
      children: [
        label('左'),
        Strip(
          items: [
            ActionKey(
              '前轮',
              () => show(ViewMode.frontWheels),
              active: front,
              compact: compact,
            ),
            ActionKey(
              '后轮',
              () => show(ViewMode.rearWheels),
              active: !front,
              compact: compact,
            ),
          ],
        ),
        label('右'),
      ],
    );
  }

  @override
  Widget build(BuildContext context) {
    final size = MediaQuery.sizeOf(context);
    final safe = MediaQuery.paddingOf(context);
    // Same split as Scene::draw. The native texture extends under the safe area.
    final left = math.min(size.height * 8 / 11, size.width * .4) - safe.left;
    final edge = compact ? 10.0 : 24.0;
    final top = compact ? 50.0 : 68.0;
    return SafeArea(
      child: Stack(
        fit: StackFit.expand,
        children: [
          if (v.view == ViewMode.split)
            Row(
              children: [
                SizedBox(
                  width: left,
                  child: _BirdPane(v.side, host, top: top),
                ),
                Expanded(
                  child: _ExpandPane(
                    '放大单路',
                    '${sides[v.side]}视',
                    top: top,
                    expand: () => show(ViewMode.camera),
                  ),
                ),
              ],
            )
          else if (v.view == ViewMode.orbit)
            Positioned(
              right: edge,
              top: top,
              child: Strip(
                items: [
                  ActionKey(
                    '复位视角',
                    () => host.send(Command.reset),
                    glyph: const SymbolIcon(SymbolId.reset, size: 19),
                    hideLabel: compact,
                    compact: compact,
                  ),
                ],
              ),
            )
          else
            Positioned(
              left: edge,
              right: edge,
              top: top,
              child: v.view.tab == ParkingTab.wheels
                  ? wheels()
                  : Align(
                      alignment: Alignment.centerLeft,
                      child: detailControls(),
                    ),
            ),
          Positioned(
            left: edge,
            right: edge,
            bottom: compact ? 8 : 16,
            child: Center(child: tabs()),
          ),
        ],
      ),
    );
  }
}

class _BirdPane extends StatelessWidget {
  const _BirdPane(this.side, this.host, {required this.top});
  final int side;
  final Session host;
  final double top;

  Widget pin(int index, Alignment alignment) {
    final selected = side == index;
    return Align(
      alignment: alignment,
      child: Touch(
        '${sides[index]}视角',
        () => host.show(ViewMode.split, index),
        selected: selected,
        radius: 22,
        SizedBox.square(
          dimension: 44,
          child: Center(
            child: Container(
              width: 34,
              height: 34,
              alignment: Alignment.center,
              decoration: BoxDecoration(
                color: selected ? Colors.white : const Color(0xd814161c),
                shape: BoxShape.circle,
                border: Border.all(color: Colors.white24),
                boxShadow: const [
                  BoxShadow(color: Colors.black26, blurRadius: 8),
                ],
              ),
              child: Text(
                sides[index],
                style: TextStyle(
                  color: selected ? ink : Colors.white,
                  fontSize: 13,
                  fontWeight: FontWeight.w600,
                ),
              ),
            ),
          ),
        ),
      ),
    );
  }

  @override
  Widget build(BuildContext context) => Stack(
    fit: StackFit.expand,
    children: [
      _ExpandPane(
        '放大鸟瞰',
        '鸟瞰',
        top: top,
        expand: () => host.show(ViewMode.bird, side),
      ),
      Positioned(
        left: 6,
        right: 6,
        top: top,
        bottom: 16,
        child: Stack(
          children: [
            pin(0, Alignment.topCenter),
            pin(1, Alignment.centerRight),
            pin(2, Alignment.bottomCenter),
            pin(3, Alignment.centerLeft),
          ],
        ),
      ),
    ],
  );
}

class _ExpandPane extends StatelessWidget {
  const _ExpandPane(
    this.label,
    this.title, {
    required this.top,
    required this.expand,
  });
  final String label, title;
  final double top;
  final VoidCallback expand;

  @override
  Widget build(BuildContext context) => Semantics(
    label: label,
    button: true,
    child: GestureDetector(
      behavior: HitTestBehavior.opaque,
      onTap: expand,
      child: Padding(
        padding: EdgeInsets.only(left: 12, top: top + 6),
        child: Align(
          alignment: Alignment.topLeft,
          child: ExcludeSemantics(child: _Label(title, expandable: true)),
        ),
      ),
    ),
  );
}

class _Label extends StatelessWidget {
  const _Label(this.text, {this.expandable = false});
  final String text;
  final bool expandable;

  @override
  Widget build(BuildContext context) => DecoratedBox(
    decoration: BoxDecoration(
      color: const Color(0xd8141518),
      borderRadius: BorderRadius.circular(999),
    ),
    child: Padding(
      padding: const EdgeInsets.symmetric(horizontal: 10, vertical: 6),
      child: Row(
        mainAxisSize: MainAxisSize.min,
        children: [
          if (expandable) ...[
            const Icon(Icons.fullscreen_rounded, size: 17, color: Colors.white),
            const SizedBox(width: 4),
          ],
          Text(
            text,
            style: const TextStyle(
              color: Colors.white,
              fontSize: 13,
              fontWeight: FontWeight.w600,
            ),
          ),
        ],
      ),
    ),
  );
}
