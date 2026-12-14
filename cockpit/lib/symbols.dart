import 'dart:math' as math;

import 'package:material_ui/material_ui.dart';

import 'glass.dart';

enum SymbolId {
  wordmark,
  home,
  surround,
  recorder,
  fan,
  bird,
  wheel,
  reset,
  settings,
  split,
  quad,
  camera,
  guides,
  underbody,
  defrostFront,
  defrostRear,
  ventFace,
  ventFeet,
  seat,
}

/// Shared 28-unit automotive vector line art. The wide wordmark uses the same height.
class SymbolIcon extends StatelessWidget {
  const SymbolIcon(this.id, {super.key, this.size = 24, this.color});
  final SymbolId id;
  final double size;
  final Color? color;
  @override
  Widget build(BuildContext context) => CustomPaint(
    size: Size(id == SymbolId.wordmark ? size * 4.0 : size, size),
    painter: _Symbol(
      id,
      color ?? IconTheme.of(context).color ?? context.primaryInk,
    ),
  );
}

class _Symbol extends CustomPainter {
  _Symbol(this.id, this.ink);
  final SymbolId id;
  final Color ink;

  @override
  void paint(Canvas canvas, Size size) {
    canvas.scale(size.height / 28);
    final pen = Paint()
      ..color = ink
      ..style = PaintingStyle.stroke
      ..strokeCap = StrokeCap.round
      ..strokeJoin = StrokeJoin.round
      ..strokeWidth = 1.9;
    final fill = Paint()..color = ink;
    void line(double x, double y, double u, double v) =>
        canvas.drawLine(Offset(x, y), Offset(u, v), pen);
    void ring(double x, double y, double r) =>
        canvas.drawCircle(Offset(x, y), r, pen);
    void shape(Path path) => canvas.drawPath(path, pen);
    void quad(double x, double y, double w, double h, double r) =>
        canvas.drawRRect(
          RRect.fromRectAndRadius(
            Rect.fromLTWH(x, y, w, h),
            Radius.circular(r),
          ),
          pen,
        );
    const origin = Offset(14, 14);
    switch (id) {
      case SymbolId.wordmark:
        // Three sleek aerodynamic vanes + geometric OSV wordmark.
        for (var i = 0; i < 3; ++i) {
          final x = 1.0 + i * 9.5;
          canvas.drawPath(
            Path()
              ..moveTo(x, 23.5)
              ..lineTo(x + 10.5, 4.5)
              ..lineTo(x + 16.5, 4.5)
              ..lineTo(x + 6, 23.5)
              ..close(),
            fill,
          );
        }
        pen.strokeWidth = 3.2;
        pen.strokeCap = StrokeCap.butt;
        quad(46, 6.5, 16.5, 15, 7);
        shape(
          Path()
            ..moveTo(86, 6.5)
            ..lineTo(74.5, 6.5)
            ..cubicTo(68.5, 6.5, 68.5, 14, 74.5, 14)
            ..lineTo(81.5, 14)
            ..cubicTo(87.5, 14, 87.5, 21.5, 81.5, 21.5)
            ..lineTo(69.5, 21.5),
        );
        shape(
          Path()
            ..moveTo(91.5, 5.5)
            ..lineTo(100, 22)
            ..lineTo(101.5, 22)
            ..lineTo(109.5, 5.5),
        );
      case SymbolId.home:
        quad(4.5, 4.5, 8.2, 8.2, 2.4);
        quad(15.3, 4.5, 8.2, 8.2, 2.4);
        quad(4.5, 15.3, 8.2, 8.2, 2.4);
        quad(15.3, 15.3, 8.2, 8.2, 2.4);
      case SymbolId.surround:
        shape(
          Path()
            ..moveTo(6.5, 16)
            ..lineTo(6.5, 12.2)
            ..lineTo(9.4, 7.2)
            ..quadraticBezierTo(10, 6.2, 11.4, 6.2)
            ..lineTo(16.6, 6.2)
            ..quadraticBezierTo(18, 6.2, 18.6, 7.2)
            ..lineTo(21.5, 12.2)
            ..lineTo(21.5, 16),
        );
        line(7.5, 11.8, 20.5, 11.8);
        line(9.2, 15.2, 10.6, 15.2);
        line(17.4, 15.2, 18.8, 15.2);
        shape(
          Path()
            ..moveTo(3.2, 16)
            ..cubicTo(-2, 22.8, 19.8, 25.5, 24.8, 19.6)
            ..quadraticBezierTo(27.2, 17.5, 24.8, 16),
        );
        shape(
          Path()
            ..moveTo(18, 18.6)
            ..lineTo(15.2, 22)
            ..lineTo(18.5, 24.5),
        );
      case SymbolId.recorder:
        quad(2.8, 5.5, 16.4, 17, 4.2);
        shape(
          Path()
            ..moveTo(19.2, 10.6)
            ..lineTo(25.0, 7.4)
            ..lineTo(25.0, 20.6)
            ..lineTo(19.2, 17.4),
        );
        ring(11, 14, 3.2);
      case SymbolId.fan:
        ring(14, 14, 2.2);
        canvas.translate(14, 14);
        for (int i = 0; i < 4; i++) {
          shape(
            Path()
              ..moveTo(-1.5, -2.8)
              ..cubicTo(-5.0, -8.5, 0.5, -11.5, 4.2, -9.2)
              ..cubicTo(5.4, -7.8, 2.4, -6.5, 2.0, -3.0),
          );
          canvas.rotate(math.pi / 2);
        }
      case SymbolId.bird:
        quad(8.2, 3.2, 11.6, 21.6, 4.5);
        shape(
          Path()
            ..moveTo(10.8, 9.8)
            ..quadraticBezierTo(14, 8.4, 17.2, 9.8),
        );
        line(11, 19.2, 17, 19.2);
        pen.strokeWidth = 1.6;
        for (final x in [3.6, 24.4]) {
          line(x, 6.5, x, 10.5);
          line(x, 14.5, x, 20.5);
        }
      case SymbolId.wheel:
        ring(14, 14, 10.5);
        ring(14, 14, 7.2);
        canvas.translate(origin.dx, origin.dy);
        pen.strokeWidth = 1.65;
        for (int i = 0; i < 5; i++) {
          line(0, 0, 1.6, -7.0);
          canvas.rotate(math.pi * .4);
        }
        canvas.drawCircle(Offset.zero, 2.0, fill);
      case SymbolId.reset:
        canvas.drawArc(
          const Rect.fromLTWH(4.5, 4.5, 19, 19),
          -math.pi + .38,
          math.pi * 1.72,
          false,
          pen,
        );
        shape(
          Path()
            ..moveTo(4.5, 4.5)
            ..lineTo(4.5, 10.8)
            ..lineTo(10.8, 10.8),
        );
        canvas.drawCircle(origin, 2.0, fill);
      case SymbolId.settings:
        ring(14, 14, 4.0);
        final path = Path();
        for (int i = 0; i < 6; i++) {
          final a = math.pi * i / 3;
          Offset point(double theta, double radius) =>
              origin + Offset.fromDirection(a + theta, radius);
          final first = point(-.38, 10.6);
          final corner = point(0, 12.8);
          final last = point(.38, 10.6);
          if (i == 0) {
            path.moveTo(first.dx, first.dy);
          } else {
            path.lineTo(first.dx, first.dy);
          }
          path.quadraticBezierTo(corner.dx, corner.dy, last.dx, last.dy);
        }
        shape(path..close());
      case SymbolId.split:
        quad(3.5, 5, 21, 18, 3.8);
        line(11.5, 5, 11.5, 23);
        line(6.5, 11, 8.5, 11);
        line(6.5, 14, 8.5, 14);
        line(6.5, 17, 8.5, 17);
      case SymbolId.quad:
        quad(4, 4.5, 8.5, 8.0, 2.2);
        quad(15.5, 4.5, 8.5, 8.0, 2.2);
        quad(4, 15.5, 8.5, 8.0, 2.2);
        quad(15.5, 15.5, 8.5, 8.0, 2.2);
      case SymbolId.camera:
        quad(3.5, 7.5, 21, 15, 3.2);
        shape(
          Path()
            ..moveTo(9, 7.5)
            ..lineTo(10.8, 4.8)
            ..lineTo(17.2, 4.8)
            ..lineTo(19, 7.5),
        );
        ring(14, 15, 3.8);
      case SymbolId.guides:
        shape(
          Path()
            ..moveTo(5.8, 23.5)
            ..cubicTo(6.8, 14, 9.2, 7.8, 12.6, 4.5),
        );
        shape(
          Path()
            ..moveTo(22.2, 23.5)
            ..cubicTo(21.2, 14, 18.8, 7.8, 15.4, 4.5),
        );
        line(8.5, 17.5, 19.5, 17.5);
        line(10.4, 11.5, 17.6, 11.5);
      case SymbolId.underbody:
        shape(
          Path()
            ..moveTo(4, 10.5)
            ..lineTo(14, 5.2)
            ..lineTo(24, 10.5)
            ..lineTo(14, 15.8)
            ..close(),
        );
        shape(
          Path()
            ..moveTo(4.5, 15.2)
            ..lineTo(14, 20.2)
            ..lineTo(23.5, 15.2),
        );
        shape(
          Path()
            ..moveTo(6.5, 19.6)
            ..lineTo(14, 23.5)
            ..lineTo(21.5, 19.6),
        );
      case SymbolId.defrostFront:
        shape(
          Path()
            ..moveTo(4, 10.2)
            ..quadraticBezierTo(14, 5.5, 24, 10.2)
            ..lineTo(21.2, 18.6)
            ..quadraticBezierTo(14, 15.4, 6.8, 18.6)
            ..close(),
        );
        for (final x in [9.8, 14.0, 18.2]) {
          shape(
            Path()
              ..moveTo(x, 22.8)
              ..cubicTo(x - 1.4, 19.8, x + 1.4, 16.4, x, 13.0),
          );
        }
      case SymbolId.defrostRear:
        quad(4.5, 6.8, 19, 12, 2.4);
        for (final x in [9.8, 14.0, 18.2]) {
          shape(
            Path()
              ..moveTo(x, 23.0)
              ..cubicTo(x - 1.3, 19.6, x + 1.3, 15.6, x, 11.8),
          );
        }
      case SymbolId.ventFace:
        ring(18.6, 8.2, 2.5);
        shape(
          Path()
            ..moveTo(21.0, 22.4)
            ..lineTo(16.8, 18.0)
            ..lineTo(18.2, 12.4),
        );
        line(4.5, 10.2, 13.4, 10.2);
        shape(
          Path()
            ..moveTo(10.8, 7.6)
            ..lineTo(13.6, 10.2)
            ..lineTo(10.8, 12.8),
        );
      case SymbolId.ventFeet:
        ring(18.6, 7.6, 2.4);
        shape(
          Path()
            ..moveTo(18.2, 11.8)
            ..lineTo(16.6, 16.8)
            ..lineTo(13.0, 22.0),
        );
        line(4.8, 15.4, 11.4, 20.6);
        shape(
          Path()
            ..moveTo(11.0, 17.4)
            ..lineTo(11.6, 20.8)
            ..lineTo(8.0, 20.8),
        );
      case SymbolId.seat:
        shape(
          Path()
            ..moveTo(18.0, 5.5)
            ..cubicTo(15.6, 5.5, 14.8, 7.8, 14.2, 14.8)
            ..lineTo(7.5, 15.6)
            ..cubicTo(5.5, 15.8, 5.5, 19.0, 7.8, 19.0)
            ..lineTo(19.0, 19.0)
            ..cubicTo(20.6, 19.0, 21.4, 17.4, 20.6, 13.8)
            ..lineTo(19.5, 6.6),
        );
        line(8.2, 22.6, 19.2, 22.6);
    }
  }

  @override
  bool shouldRepaint(_Symbol old) => old.ink != ink || old.id != id;
}
