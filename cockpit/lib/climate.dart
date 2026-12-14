import 'package:material_ui/material_ui.dart';

import 'glass.dart';
import 'symbols.dart';

class Climate {
  double left = 22, right = 23, fan = 3;
  bool sync = false,
      ac = true,
      auto = true,
      cycle = false,
      power = true,
      ventWindow = false,
      ventFace = true,
      ventFeet = true,
      frontDefrost = false,
      rearDefrost = false;
  int driverSeat = 0; // 0: off, 1: cool, 2: heat
  int passSeat = 0;

  void adjust(bool driver, double delta) {
    final value = ((driver ? left : right) + delta).clamp(16.0, 30.0);
    if (driver || sync) left = value;
    if (!driver || sync) right = value;
  }
}

class _CabinAirflow extends StatelessWidget {
  const _CabinAirflow(this.climate);
  final Climate climate;

  @override
  Widget build(BuildContext context) => SizedBox(
    width: 176,
    height: 112,
    child: CustomPaint(
      painter: _AirflowPainter(
        climate,
        dark: context.dark,
        lineInk: context.primaryInk.withValues(alpha: 0.24),
      ),
    ),
  );
}

class _AirflowPainter extends CustomPainter {
  _AirflowPainter(this.c, {required this.dark, required this.lineInk});
  final Climate c;
  final bool dark;
  final Color lineInk;

  @override
  void paint(Canvas canvas, Size size) {
    final w = size.width;
    final h = size.height;
    final cx = w * 0.5;
    final leftColor = thermalColor(c.left, active: c.power, dark: dark);
    final rightColor = thermalColor(c.right, active: c.power, dark: dark);

    // Subtle dual-zone thermal aura
    if (c.power && c.fan > 0) {
      for (final isLeft in [true, false]) {
        final col = isLeft ? leftColor : rightColor;
        final center = Offset(w * (isLeft ? 0.30 : 0.70), h * 0.62);
        final aura = Paint()
          ..shader = RadialGradient(
            colors: [col.withValues(alpha: dark ? 0.28 : 0.20), col.withValues(alpha: 0)],
          ).createShader(Rect.fromCircle(center: center, radius: w * 0.32));
        canvas.drawCircle(center, w * 0.32, aura);
      }
    }

    final framePen = Paint()
      ..color = lineInk
      ..style = PaintingStyle.stroke
      ..strokeWidth = 1.4
      ..strokeCap = StrokeCap.round;

    // Windshield & dashboard silhouette
    final windshield = Path()
      ..moveTo(w * 0.16, h * 0.40)
      ..lineTo(w * 0.25, h * 0.10)
      ..quadraticBezierTo(cx, h * 0.03, w * 0.75, h * 0.10)
      ..lineTo(w * 0.84, h * 0.40);
    canvas.drawPath(windshield, framePen);

    final dash = Path()
      ..moveTo(w * 0.07, h * 0.47)
      ..quadraticBezierTo(cx, h * 0.36, w * 0.93, h * 0.47);
    canvas.drawPath(dash, framePen);

    // Symmetrical panoramic dashboard & center floating console
    canvas.drawRRect(
      RRect.fromRectAndRadius(
        Rect.fromCenter(center: Offset(cx, h * 0.45), width: 32, height: 18),
        const Radius.circular(4),
      ),
      framePen,
    );
    for (final vx in [0.18, 0.36, 0.64, 0.82]) {
      canvas.drawRRect(
        RRect.fromRectAndRadius(
          Rect.fromCenter(center: Offset(w * vx, h * 0.47), width: 14, height: 4),
          const Radius.circular(2),
        ),
        framePen,
      );
    }

    // Subtle front seatback silhouettes
    final seatPen = Paint()
      ..color = lineInk.withValues(alpha: 0.16)
      ..style = PaintingStyle.stroke
      ..strokeWidth = 1.2;
    for (final sx in [0.27, 0.73]) {
      canvas.drawRRect(
        RRect.fromRectAndRadius(
          Rect.fromCenter(center: Offset(w * sx, h * 0.80), width: 26, height: 22),
          const Radius.circular(7),
        ),
        seatPen,
      );
    }

    if (!c.power || c.fan <= 0) return;

    final strength = 1.3 + (c.fan / 7.0) * 1.4;
    void drawWave(Offset p0, Offset c1, Offset c2, Offset p1, Color color) {
      final path = Path()
        ..moveTo(p0.dx, p0.dy)
        ..cubicTo(c1.dx, c1.dy, c2.dx, c2.dy, p1.dx, p1.dy);
      canvas.drawPath(
        path,
        Paint()
          ..color = color.withValues(alpha: 0.25)
          ..style = PaintingStyle.stroke
          ..strokeWidth = strength + 3.0
          ..strokeCap = StrokeCap.round,
      );
      canvas.drawPath(
        path,
        Paint()
          ..color = color.withValues(alpha: 0.90)
          ..style = PaintingStyle.stroke
          ..strokeWidth = strength
          ..strokeCap = StrokeCap.round,
      );
    }

    if (c.ventWindow || c.frontDefrost) {
      for (final ratio in [0.32, 0.44, 0.56, 0.68]) {
        final col = ratio < 0.5 ? leftColor : rightColor;
        final sx = w * ratio;
        drawWave(
          Offset(sx, h * 0.39),
          Offset(sx - 5, h * 0.28),
          Offset(sx + 5, h * 0.20),
          Offset(sx + (ratio - 0.5) * 10, h * 0.12),
          col,
        );
      }
    }
    if (c.ventFace) {
      for (final ratio in [0.18, 0.37, 0.63, 0.82]) {
        final col = ratio < 0.5 ? leftColor : rightColor;
        final sx = w * ratio;
        final spread = (ratio - 0.5) * 18;
        drawWave(
          Offset(sx, h * 0.50),
          Offset(sx + spread * 0.3, h * 0.62),
          Offset(sx + spread * 0.7 - 4, h * 0.72),
          Offset(sx + spread, h * 0.82),
          col,
        );
      }
    }
    if (c.ventFeet) {
      for (final ratio in [0.28, 0.72]) {
        final col = ratio < 0.5 ? leftColor : rightColor;
        final sx = w * ratio;
        drawWave(
          Offset(sx - 6, h * 0.66),
          Offset(sx - 2, h * 0.77),
          Offset(sx - 9, h * 0.85),
          Offset(sx - 4, h * 0.96),
          col,
        );
        drawWave(
          Offset(sx + 6, h * 0.66),
          Offset(sx + 9, h * 0.77),
          Offset(sx + 2, h * 0.85),
          Offset(sx + 7, h * 0.96),
          col,
        );
      }
    }
  }

  @override
  bool shouldRepaint(_AirflowPainter old) => true;
}

class ClimatePanel extends StatelessWidget {
  const ClimatePanel({super.key, required this.climate, required this.update});
  final Climate climate;
  final void Function(VoidCallback change) update;

  Widget _tempButton(
    BuildContext context,
    String semantics,
    IconData icon,
    VoidCallback onTap,
  ) => HairlineCircle(
    size: 38,
    label: semantics,
    onTap: onTap,
    child: Icon(icon, size: 19, color: context.primaryInk),
  );

  Widget zone(BuildContext context, bool driver) {
    final value = driver ? climate.left : climate.right;
    final glow = thermalColor(value, active: climate.power, dark: context.dark);
    final seatMode = driver ? climate.driverSeat : climate.passSeat;
    final seatLabel = seatMode == 0
        ? '座椅'
        : seatMode == 1
            ? '通风'
            : '加热';
    final seatTint = seatMode == 1
        ? coolCyan
        : seatMode == 2
            ? warmAmber
            : context.secondaryInk;

    return Container(
      padding: const EdgeInsets.symmetric(horizontal: 16, vertical: 12),
      decoration: BoxDecoration(
        color: context.tileSurface,
        borderRadius: BorderRadius.circular(20),
        border: Border.all(
          color: climate.power
              ? glow.withValues(alpha: 0.28)
              : context.tileBorder,
        ),
      ),
      child: Column(
        mainAxisSize: MainAxisSize.min,
        children: [
          Row(
            mainAxisSize: MainAxisSize.min,
            children: [
              Text(
                driver ? '主驾' : '副驾',
                style: TextStyle(
                  color: context.secondaryInk,
                  fontSize: 13,
                  fontWeight: FontWeight.w600,
                ),
              ),
              const SizedBox(width: 10),
              Touch(
                '${driver ? '主驾' : '副驾'}座椅调节',
                () => update(() {
                  if (driver) {
                    climate.driverSeat = (climate.driverSeat + 1) % 3;
                  } else {
                    climate.passSeat = (climate.passSeat + 1) % 3;
                  }
                }),
                radius: 10,
                Container(
                  padding: const EdgeInsets.symmetric(horizontal: 8, vertical: 3),
                  decoration: BoxDecoration(
                    color: seatMode != 0
                        ? seatTint.withValues(alpha: 0.18)
                        : Colors.transparent,
                    borderRadius: BorderRadius.circular(9),
                    border: Border.all(
                      color: seatMode != 0
                          ? seatTint.withValues(alpha: 0.5)
                          : context.line,
                    ),
                  ),
                  child: Row(
                    mainAxisSize: MainAxisSize.min,
                    children: [
                      SymbolIcon(SymbolId.seat, size: 15, color: seatTint),
                      const SizedBox(width: 4),
                      Text(
                        seatLabel,
                        style: TextStyle(
                          fontSize: 11,
                          fontWeight: FontWeight.w600,
                          color: seatTint,
                        ),
                      ),
                    ],
                  ),
                ),
              ),
            ],
          ),
          const SizedBox(height: 8),
          Row(
            mainAxisSize: MainAxisSize.min,
            children: [
              _tempButton(
                context,
                '降低温度',
                Icons.remove_rounded,
                () => update(() {
                  climate.power = true;
                  climate.adjust(driver, -.5);
                }),
              ),
              SizedBox(
                width: 122,
                child: FittedBox(
                  fit: BoxFit.scaleDown,
                  child: Text(
                    climate.power ? '${value.toStringAsFixed(1)}°' : 'OFF',
                    textAlign: TextAlign.center,
                    style: TextStyle(
                      fontSize: 40,
                      fontWeight: FontWeight.w300,
                      color: climate.power ? context.primaryInk : context.mutedInk,
                      fontFeatures: const [FontFeature.tabularFigures()],
                    ),
                  ),
                ),
              ),
              _tempButton(
                context,
                '升高温度',
                Icons.add_rounded,
                () => update(() {
                  climate.power = true;
                  climate.adjust(driver, .5);
                }),
              ),
            ],
          ),
        ],
      ),
    );
  }

  @override
  Widget build(BuildContext context) {
    final c = climate;
    return Column(
      mainAxisSize: MainAxisSize.min,
      children: [
        // Top Dual-Zone Hero + Center Cabin Airflow Graphic
        Row(
          mainAxisSize: MainAxisSize.min,
          children: [
            zone(context, true),
            const SizedBox(width: 16),
            Column(
              mainAxisSize: MainAxisSize.min,
              children: [
                _CabinAirflow(c),
                const SizedBox(height: 6),
                Row(
                  mainAxisSize: MainAxisSize.min,
                  children: [
                    ActionKey(
                      '空调',
                      () => update(() => c.power = !c.power),
                      active: c.power,
                      icon: Icons.power_settings_new_rounded,
                      compact: true,
                    ),
                    const SizedBox(width: 6),
                    ActionKey(
                      'SYNC',
                      () => update(() {
                        c.sync = !c.sync;
                        if (c.sync) c.right = c.left;
                      }),
                      active: c.sync,
                      compact: true,
                    ),
                  ],
                ),
              ],
            ),
            const SizedBox(width: 16),
            zone(context, false),
          ],
        ),
        const SizedBox(height: 14),

        // Middle: Segmented Tactile Fan Level Bar + Airflow Direction Toggles
        Row(
          mainAxisSize: MainAxisSize.min,
          children: [
            Container(
              padding: const EdgeInsets.symmetric(horizontal: 10, vertical: 6),
              decoration: BoxDecoration(
                color: context.tileSurface,
                borderRadius: BorderRadius.circular(16),
                border: Border.all(color: context.tileBorder),
              ),
              child: Row(
                mainAxisSize: MainAxisSize.min,
                children: [
                  SymbolIcon(
                    SymbolId.fan,
                    size: 18,
                    color: c.power ? context.hudCyan : context.mutedInk,
                  ),
                  const SizedBox(width: 6),
                  Text(
                    '风量 ${c.power ? c.fan.round() : 0}',
                    style: TextStyle(
                      fontSize: 13,
                      fontWeight: FontWeight.w600,
                      color: context.primaryInk,
                      fontFeatures: const [FontFeature.tabularFigures()],
                    ),
                  ),
                  const SizedBox(width: 10),
                  Touch(
                    '降低风量',
                    c.power && c.fan > 0
                        ? () => update(() {
                              c.auto = false;
                              c.fan = (c.fan - 1).clamp(0, 7);
                            })
                        : null,
                    radius: 8,
                    SizedBox(
                      width: 28,
                      height: 28,
                      child: Icon(
                        Icons.remove_rounded,
                        size: 18,
                        color: context.secondaryInk,
                      ),
                    ),
                  ),
                  const SizedBox(width: 4),
                  for (int lvl = 1; lvl <= 7; lvl++)
                    Touch(
                      '风量 $lvl 档',
                      () => update(() {
                        c.power = true;
                        c.auto = false;
                        c.fan = lvl.toDouble();
                      }),
                      radius: 6,
                      Container(
                        width: 24,
                        height: 18,
                        margin: const EdgeInsets.symmetric(horizontal: 2),
                        decoration: BoxDecoration(
                          borderRadius: BorderRadius.circular(5),
                          color: c.power && c.fan.round() >= lvl
                              ? context.hudCyan
                              : context.line,
                        ),
                      ),
                    ),
                  const SizedBox(width: 4),
                  Touch(
                    '增大风量',
                    c.power && c.fan < 7
                        ? () => update(() {
                              c.power = true;
                              c.auto = false;
                              c.fan = (c.fan + 1).clamp(0, 7);
                            })
                        : null,
                    radius: 8,
                    SizedBox(
                      width: 28,
                      height: 28,
                      child: Icon(
                        Icons.add_rounded,
                        size: 18,
                        color: context.secondaryInk,
                      ),
                    ),
                  ),
                ],
              ),
            ),
            const SizedBox(width: 12),
            Container(
              padding: const EdgeInsets.symmetric(horizontal: 6, vertical: 4),
              decoration: BoxDecoration(
                color: context.tileSurface,
                borderRadius: BorderRadius.circular(16),
                border: Border.all(color: context.tileBorder),
              ),
              child: Row(
                mainAxisSize: MainAxisSize.min,
                children: [
                  ActionKey(
                    '吹窗',
                    () => update(() {
                      c.power = true;
                      c.auto = false;
                      c.ventWindow = !c.ventWindow;
                    }),
                    glyph: const SymbolIcon(SymbolId.defrostFront, size: 17),
                    active: c.power && c.ventWindow,
                    compact: true,
                    hideLabel: true,
                  ),
                  ActionKey(
                    '吹面',
                    () => update(() {
                      c.power = true;
                      c.auto = false;
                      c.ventFace = !c.ventFace;
                    }),
                    glyph: const SymbolIcon(SymbolId.ventFace, size: 17),
                    active: c.power && c.ventFace,
                    compact: true,
                    hideLabel: true,
                  ),
                  ActionKey(
                    '吹脚',
                    () => update(() {
                      c.power = true;
                      c.auto = false;
                      c.ventFeet = !c.ventFeet;
                    }),
                    glyph: const SymbolIcon(SymbolId.ventFeet, size: 17),
                    active: c.power && c.ventFeet,
                    compact: true,
                    hideLabel: true,
                  ),
                ],
              ),
            ),
          ],
        ),
        const SizedBox(height: 10),

        // Bottom: Mode & Defrost Function Pills
        Row(
          mainAxisSize: MainAxisSize.min,
          children: [
            ActionKey(
              'AUTO',
              () => update(() {
                c.power = true;
                c.auto = !c.auto;
                if (c.auto) {
                  c.ac = true;
                  c.frontDefrost = false;
                  c.ventFace = true;
                  c.ventFeet = true;
                }
              }),
              active: c.auto && c.power,
              compact: true,
            ),
            const SizedBox(width: 6),
            ActionKey(
              'A/C',
              () => update(() => c.ac = !c.ac),
              icon: Icons.ac_unit_rounded,
              active: c.ac && c.power,
              compact: true,
            ),
            const SizedBox(width: 6),
            ActionKey(
              '内循环',
              () => update(() => c.cycle = !c.cycle),
              active: c.cycle && c.power,
              icon: Icons.loop_rounded,
              compact: true,
            ),
            const SizedBox(width: 6),
            ActionKey(
              '前除雾',
              () => update(() {
                c.frontDefrost = !c.frontDefrost;
                if (c.frontDefrost) {
                  c.power = true;
                  c.ventWindow = true;
                  c.ac = true;
                  if (c.fan < 5) c.fan = 5;
                }
              }),
              glyph: const SymbolIcon(SymbolId.defrostFront, size: 17),
              active: c.frontDefrost && c.power,
              color: c.frontDefrost && c.power ? warmAmber : null,
              compact: true,
            ),
            const SizedBox(width: 6),
            ActionKey(
              '后除霜',
              () => update(() => c.rearDefrost = !c.rearDefrost),
              glyph: const SymbolIcon(SymbolId.defrostRear, size: 17),
              active: c.rearDefrost,
              color: c.rearDefrost ? warmAmber : null,
              compact: true,
            ),
          ],
        ),
      ],
    );
  }
}
