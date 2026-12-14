import 'dart:ui' show ImageFilter;

import 'package:material_ui/material_ui.dart';

const ink = Color(0xff141518);
const warning = Color(0xffdc2626);
const coolCyan = Color(0xff141518);
const comfortMint = Color(0xff141518);
const warmAmber = Color(0xffb45309);
const sapphire = Color(0xff141518);

/// Editorial Monochrome Ceramic & Obsidian color system inspired by luxury sports EV cockpits.
/// Day uses pure crisp white cards over a `#F3F4F6` porcelain studio canvas with Jet-Black accents;
/// Night inverts cleanly to `#1A1B1F` matte carbon cards with crisp alabaster accents.
extension CockpitColors on BuildContext {
  bool get dark => Theme.of(this).brightness == Brightness.dark;
  Color get primaryInk =>
      dark ? const Color(0xfff4f5f7) : const Color(0xff141518);
  Color get secondaryInk =>
      dark ? const Color(0xff9ca0a8) : const Color(0xff6b6e76);
  Color get mutedInk =>
      dark ? const Color(0xff686c75) : const Color(0xffa2a6af);
  Color get accent => dark ? const Color(0xfff4f5f7) : const Color(0xff141518);
  Color get hudCyan => accent;
  Color get cardFill => dark ? const Color(0xf0191a1f) : const Color(0xfaffffff);
  Color get line => primaryInk.withValues(alpha: dark ? 0.11 : 0.08);
  Color get hairline =>
      dark ? const Color(0xff454852) : const Color(0xff26272c);
  Color get selectedSurface =>
      dark ? const Color(0x24ffffff) : const Color(0x10141518);
  Color get tileSurface =>
      dark ? const Color(0x1affffff) : const Color(0x52ffffff);
  Color get tileBorder =>
      dark ? const Color(0x22ffffff) : const Color(0xa6ffffff);
}

Color thermalColor(double tempC, {bool active = true, bool dark = false}) {
  if (!active) return const Color(0xff8e929c);
  if (tempC <= 21.0) return const Color(0xff3b82f6);
  if (tempC <= 24.5) {
    return dark ? const Color(0xffcbd5e1) : const Color(0xff64748b);
  }
  return const Color(0xffd97706);
}

class Glass extends StatelessWidget {
  const Glass({
    super.key,
    required this.child,
    this.radius = 20,
    this.padding = const EdgeInsets.all(6),
    this.dense = false,
    this.alert = false,
    this.borderColor,
    this.blurSigma,
  });

  final Widget child;
  final bool dense, alert;
  final double radius;
  final EdgeInsetsGeometry padding;
  final Color? borderColor;
  final double? blurSigma;

  @override
  Widget build(BuildContext context) {
    final r = BorderRadius.circular(radius);
    final dark = context.dark;
    final blur = blurSigma ?? (dense ? 36.0 : 28.0);
    final rim =
        borderColor ??
        (alert
            ? const Color(0x99fca5a5)
            : Color(dark ? 0x2effffff : 0xeeffffff));
    return DecoratedBox(
      decoration: BoxDecoration(
        borderRadius: r,
        boxShadow: [
          BoxShadow(
            color: Color(
              alert
                  ? 0x44dc2626
                  : dark
                  ? 0x52000000
                  : 0x160f172a,
            ),
            blurRadius: dense ? 34 : 26,
            offset: const Offset(0, 10),
          ),
        ],
      ),
      child: ClipRRect(
        borderRadius: r,
        child: BackdropFilter(
          filter: ImageFilter.blur(sigmaX: blur, sigmaY: blur),
          child: Container(
            padding: padding,
            decoration: BoxDecoration(
              borderRadius: r,
              border: Border.all(color: rim, width: 1.15),
              color: alert
                  ? const Color(0xe6991b1b)
                  : dark
                  ? Color(dense ? 0xd216181e : 0xa816181e)
                  : Color(dense ? 0xdbffffff : 0xb2ffffff),
            ),
            child: child,
          ),
        ),
      ),
    );
  }
}

/// Pure solid white / matte carbon Bento Card without expensive blur for crisp grid tiles.
class BentoCard extends StatelessWidget {
  const BentoCard({
    super.key,
    required this.child,
    this.padding = const EdgeInsets.all(14),
    this.radius = 18,
    this.inverted = false,
    this.onTap,
    this.semanticsLabel,
  });

  final Widget child;
  final EdgeInsetsGeometry padding;
  final double radius;
  final bool inverted;
  final VoidCallback? onTap;
  final String? semanticsLabel;

  @override
  Widget build(BuildContext context) {
    final dark = context.dark;
    final bg = inverted
        ? (dark ? const Color(0xff0b0c0e) : const Color(0xff111214))
        : (dark ? const Color(0xff1a1b20) : Colors.white);
    final border = inverted
        ? (dark ? const Color(0xff262830) : Colors.transparent)
        : (dark ? const Color(0xff262830) : const Color(0xffeceef2));
    final card = Container(
      padding: padding,
      decoration: BoxDecoration(
        color: bg,
        borderRadius: BorderRadius.circular(radius),
        border: Border.all(color: border, width: 0.8),
        boxShadow: [
          BoxShadow(
            color: Color(dark ? 0x36000000 : 0x0a000000),
            blurRadius: 18,
            offset: const Offset(0, 5),
          ),
        ],
      ),
      child: child,
    );
    if (onTap == null) return card;
    return Touch(semanticsLabel ?? '', onTap, radius: radius, card);
  }
}

/// Fine 1.2px hairline circular button/gauge matching the Aston Vantage reference style.
class HairlineCircle extends StatelessWidget {
  const HairlineCircle({
    super.key,
    required this.size,
    required this.child,
    this.onTap,
    this.label = '',
    this.filled = false,
  });

  final double size;
  final Widget child;
  final VoidCallback? onTap;
  final String label;
  final bool filled;

  @override
  Widget build(BuildContext context) {
    final box = Container(
      width: size,
      height: size,
      alignment: Alignment.center,
      decoration: BoxDecoration(
        shape: BoxShape.circle,
        color: filled ? context.accent : Colors.transparent,
        border: Border.all(
          color: filled ? context.accent : context.hairline,
          width: 1.15,
        ),
      ),
      child: child,
    );
    return onTap != null ? Touch(label, onTap, radius: size / 2, box) : box;
  }
}

/// Tactile hit target with subtle visionOS-style spring press feedback.
class Touch extends StatefulWidget {
  const Touch(
    this.label,
    this.onTap,
    this.child, {
    super.key,
    this.selected = false,
    this.radius = 16,
  });
  final String label;
  final Widget child;
  final VoidCallback? onTap;
  final bool selected;
  final double radius;

  @override
  State<Touch> createState() => _TouchState();
}

class _TouchState extends State<Touch> {
  bool _pressed = false;

  @override
  Widget build(BuildContext context) {
    return Semantics(
      button: true,
      label: widget.label,
      selected: widget.selected,
      enabled: widget.onTap != null,
      child: AnimatedScale(
        scale: _pressed && widget.onTap != null ? 0.96 : 1.0,
        duration: const Duration(milliseconds: 90),
        curve: Curves.easeOutCubic,
        child: Material(
          type: MaterialType.transparency,
          child: InkWell(
            borderRadius: BorderRadius.circular(widget.radius),
            onTap: widget.onTap,
            onHighlightChanged: (v) {
              if (_pressed != v) setState(() => _pressed = v);
            },
            highlightColor: context.selectedSurface,
            hoverColor: context.primaryInk.withValues(alpha: 0.05),
            child: ExcludeSemantics(child: widget.child),
          ),
        ),
      ),
    );
  }
}

class ActionKey extends StatelessWidget {
  const ActionKey(
    this.label,
    this.action, {
    super.key,
    this.icon,
    this.glyph,
    this.active = false,
    this.color,
    this.large = false,
    this.hideLabel = false,
    this.compact = false,
    this.outlined = false,
  });
  final IconData? icon;
  final Widget? glyph;
  final String label;
  final VoidCallback? action;
  final bool active, large, hideLabel, compact, outlined;
  final Color? color;

  @override
  Widget build(BuildContext context) {
    final pillBg = color ?? context.accent;
    final activeFg = color != null
        ? Colors.white
        : (context.dark ? const Color(0xff111215) : Colors.white);
    final fg = action == null
        ? context.primaryInk.withValues(alpha: .30)
        : active
        ? activeFg
        : (color ?? context.primaryInk);
    final h = compact ? 33.0 : (large ? 44.0 : 37.0);
    final w = compact ? 33.0 : (large ? 44.0 : 37.0);
    final padX = hideLabel
        ? (compact ? 6.0 : 8.0)
        : large
        ? (compact ? 12.0 : 18.0)
        : (compact ? 10.0 : 14.0);
    return Touch(
      label,
      action,
      selected: active,
      radius: 999,
      AnimatedContainer(
        duration: const Duration(milliseconds: 160),
        curve: Curves.easeOutCubic,
        alignment: Alignment.center,
        constraints: BoxConstraints(minHeight: h, minWidth: w),
        decoration: BoxDecoration(
          borderRadius: BorderRadius.circular(999),
          color: active ? pillBg : Colors.transparent,
          border: outlined && !active
              ? Border.all(
                  color: (color ?? context.hairline).withValues(
                    alpha: action == null ? 0.25 : 0.75,
                  ),
                  width: 1.15,
                )
              : null,
        ),
        padding: EdgeInsets.symmetric(horizontal: padX),
        child: Row(
          mainAxisSize: MainAxisSize.min,
          children: [
            if (glyph != null)
              IconTheme(
                data: IconThemeData(
                  color: fg,
                  size: compact ? 17 : (large ? 21 : 18),
                ),
                child: glyph!,
              )
            else if (icon != null)
              Icon(icon, size: compact ? 17 : (large ? 21 : 18), color: fg),
            if ((icon != null || glyph != null) && !hideLabel)
              SizedBox(width: compact ? 5 : 7),
            if (!hideLabel)
              Text(
                label,
                style: TextStyle(
                  fontSize: compact ? 12 : (large ? 14.5 : 13),
                  fontWeight: active ? FontWeight.w600 : FontWeight.w500,
                  color: fg,
                ),
              ),
          ],
        ),
      ),
    );
  }
}

class Rule extends StatelessWidget {
  const Rule({super.key, this.height = 20});
  final double height;
  @override
  Widget build(BuildContext context) => Container(
    width: 1,
    height: height,
    margin: const EdgeInsets.symmetric(horizontal: 6),
    color: context.line,
  );
}

class Strip extends StatelessWidget {
  const Strip({
    super.key,
    required this.items,
    this.radius = 999,
    this.padding = const EdgeInsets.symmetric(horizontal: 6, vertical: 4),
    this.dense = false,
  });
  final List<Widget> items;
  final double radius;
  final EdgeInsetsGeometry padding;
  final bool dense;
  @override
  Widget build(BuildContext context) => FittedBox(
    fit: BoxFit.scaleDown,
    child: Glass(
      radius: radius,
      padding: padding,
      dense: dense,
      child: Row(mainAxisSize: MainAxisSize.min, children: items),
    ),
  );
}
