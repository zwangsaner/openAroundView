import 'package:flutter_riverpod/flutter_riverpod.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:material_ui/material_ui.dart';
import 'package:osv_cockpit/climate.dart';
import 'package:osv_cockpit/main.dart';
import 'package:osv_cockpit/native.dart';

class LocalSession extends Session {
  final List<(Command, num, num)> sent = [];
  @override
  Vehicle build() => const Vehicle(ready: true, features: 5);
  @override
  void send(Command command, [num a = 0, num b = 0]) {
    sent.add((command, a, b));
    if (command == Command.view) {
      state = Vehicle(
        ready: true,
        features: state.features,
        source: state.source,
        gear: state.gear,
        opacity: state.opacity,
        view: ViewMode.values[a.toInt()],
        side: b.toInt(),
      );
    }
  }

  void replace(Vehicle value) => state = value;
}

Future<LocalSession> launch(WidgetTester tester, Size size) async {
  tester.view.devicePixelRatio = 1;
  tester.view.physicalSize = size;
  addTearDown(tester.view.resetPhysicalSize);
  addTearDown(tester.view.resetDevicePixelRatio);
  final mock = LocalSession();
  await tester.pumpWidget(
    ProviderScope(
      overrides: [sessionProvider.overrideWith(() => mock)],
      child: const CockpitApp(),
    ),
  );
  await tester.pumpAndSettle();
  return mock;
}

void main() {
  test('texture-only updates leave cockpit controls alone', () {
    final session = LocalSession();
    const previous = Vehicle(ready: true);
    expect(
      session.updateShouldNotify(previous, const Vehicle(ready: true)),
      isFalse,
    );
    for (final changed in const [
      Vehicle(ready: true, alert: true),
      Vehicle(ready: true, gear: 'R'),
      Vehicle(ready: true, frame: 1),
      Vehicle(ready: true, view: ViewMode.orbit),
      Vehicle(ready: true, recording: true),
      Vehicle(ready: true, error: 'Camera timeout'),
      Vehicle(ready: true, scale: 1.5),
    ]) {
      expect(session.updateShouldNotify(previous, changed), isTrue);
    }
  });

  testWidgets('short drag turns the car but a tap does not', (tester) async {
    final mock = await launch(tester, const Size(890, 400));
    const center = Offset(450, 200);
    await tester.tapAt(center);
    await tester.pump(const Duration(milliseconds: 400));
    expect(mock.sent.where((event) => event.$1 == Command.drag), isEmpty);
    final gesture = await tester.startGesture(center);
    await gesture.moveBy(const Offset(7, 0));
    await gesture.moveBy(const Offset(3, 0));
    await gesture.up();
    await tester.pump(const Duration(milliseconds: 400));
    expect(
      mock.sent.any((event) => event.$1 == Command.drag && event.$2 < 0),
      isTrue,
    );
  });

  test('temperature is clamped and supports independent zones', () {
    final climate = Climate();
    climate.adjust(true, 19);
    expect(climate.left, 30);
    expect(climate.right, 23);
    climate.sync = true;
    climate.adjust(false, -12);
    expect(climate.left, 16);
    expect(climate.right, 16);
  });
  for (final size in [
    const Size(1280, 720),
    const Size(890, 400),
    const Size(640, 320),
  ]) {
    testWidgets('landscape views and camera selection at $size', (
      tester,
    ) async {
      final mock = await launch(tester, size);
      expect(tester.getCenter(find.text('P')).dy, lessThan(size.height * .25));
      await tester.tap(find.text('环视'));
      await tester.pumpAndSettle();
      expect(mock.sent.last, (Command.view, ViewMode.split.index, 2));
      expect(find.text('前轮'), findsNothing);
      expect(find.text('后轮'), findsNothing);
      expect(find.text('四路'), findsNothing);
      expect(find.text('单路'), findsNothing);
      expect(find.text('广角'), findsNothing);
      await tester.tap(find.text('右'));
      await tester.pumpAndSettle();
      expect(mock.sent.last, (Command.view, ViewMode.split.index, 1));
      await tester.tapAt(Offset(size.width * .18, size.height * .5));
      await tester.pumpAndSettle();
      expect(mock.sent.last, (Command.view, ViewMode.bird.index, 1));
      await tester.tap(find.text('回到分屏'));
      await tester.pumpAndSettle();
      expect(mock.sent.last, (Command.view, ViewMode.split.index, 1));
      await tester.tapAt(Offset(size.width * .7, size.height * .5));
      await tester.pumpAndSettle();
      expect(mock.sent.last, (Command.view, ViewMode.camera.index, 1));
      expect(find.text('透明底盘'), findsNothing);
      await tester.tap(find.text('广角'));
      await tester.pumpAndSettle();
      expect(mock.sent.last, (Command.view, ViewMode.wide.index, 1));
      await tester.tap(find.text('后'));
      await tester.pumpAndSettle();
      expect(mock.sent.last, (Command.view, ViewMode.wide.index, 2));
      await tester.tap(find.text('原图'));
      await tester.pumpAndSettle();
      expect(mock.sent.last, (Command.view, ViewMode.raw.index, 2));
      await tester.tap(find.text('回到分屏'));
      await tester.pumpAndSettle();
      expect(mock.sent.last, (Command.view, ViewMode.split.index, 2));
      await tester.tap(find.text('车轮'));
      await tester.pumpAndSettle();
      for (final axle in ['前轮', '后轮']) {
        await tester.tap(find.text(axle));
        await tester.pumpAndSettle();
        final left = tester.getCenter(find.text('左$axle'));
        final right = tester.getCenter(find.text('右$axle'));
        expect(left.dx, lessThan(size.width / 2));
        expect(right.dx, greaterThan(size.width / 2));
      }
      expect(find.text('左前轮'), findsNothing);
      await tester.tap(find.text('3D 环视'));
      await tester.pumpAndSettle();
      expect(mock.sent.last, (Command.view, ViewMode.orbit.index, 2));
      expect(find.text('右后轮'), findsNothing);
      await tester.tap(find.text('车轮'));
      await tester.pumpAndSettle();
      expect(mock.sent.last, (Command.view, ViewMode.rearWheels.index, 2));
      await tester.tap(find.text('泊车'));
      await tester.pumpAndSettle();
      expect(mock.sent.last, (Command.view, ViewMode.split.index, 2));
      expect(tester.takeException(), isNull);
    });
  }
  testWidgets('both home actions open the same parking view in drive', (
    tester,
  ) async {
    final mock = await launch(tester, const Size(1280, 720));
    for (final label in ['智能全景泊车', '环视']) {
      mock.replace(const Vehicle(ready: true, gear: 'D'));
      await tester.pumpAndSettle();
      await tester.tap(find.text(label));
      await tester.pumpAndSettle();
      expect(mock.sent.last, (Command.view, ViewMode.split.index, 0));
    }
  });

  testWidgets('recorder owns quad and returns to the original lens', (
    tester,
  ) async {
    final mock = await launch(tester, const Size(640, 320));
    mock.replace(const Vehicle(ready: true, view: ViewMode.wide, side: 1));
    await tester.pumpAndSettle();
    await tester.tap(find.bySemanticsLabel('记录仪'));
    await tester.pumpAndSettle();
    await tester.tap(find.text('四路监看'));
    await tester.pumpAndSettle();
    expect(mock.sent.last, (Command.view, ViewMode.quad.index, 1));
    expect(find.text('泊车'), findsNothing);
    expect(find.text('透明底盘'), findsNothing);
    await tester.tap(find.text('返回环视'));
    await tester.pumpAndSettle();
    expect(mock.sent.last, (Command.view, ViewMode.wide.index, 1));
    expect(find.text('广角'), findsOneWidget);
  });

  testWidgets(
    'automatic views lock camera selection and restore from native state',
    (tester) async {
      final mock = await launch(tester, const Size(890, 400));
      for (final automatic in const [
        Vehicle(
          ready: true,
          view: ViewMode.split,
          side: 3,
          features: 32,
          source: Source.stream,
        ),
        Vehicle(ready: true, view: ViewMode.split, side: 1, alert: true),
        Vehicle(
          ready: true,
          view: ViewMode.split,
          side: 2,
          alert: true,
          gear: 'R',
        ),
      ]) {
        mock.replace(automatic);
        await tester.pumpAndSettle();
        expect(find.text('左'), findsNothing);
        expect(find.text('车轮'), findsNothing);
        expect(find.bySemanticsLabel('设置'), findsNothing);
        expect(find.bySemanticsLabel('放大鸟瞰'), findsNothing);
        if (automatic.turnAssist) {
          expect(find.text('转向辅助 · 左侧影像'), findsOneWidget);
          expect(find.text('左转'), findsNothing);
          expect(find.text('右转'), findsNothing);
          expect(find.text('退出模拟'), findsNothing);
          await tester.tap(find.text('左侧摄像头'));
          expect(mock.sent.last, (Command.turnCamera, 1, 0));
        } else {
          expect(find.textContaining('侧摄像头'), findsNothing);
        }
        await tester.tapAt(const Offset(120, 220));
        await tester.tapAt(const Offset(600, 220));
        await tester.pumpAndSettle();
      }
      expect(mock.sent.where((e) => e.$1 == Command.view), isEmpty);
      mock.replace(const Vehicle(ready: true, view: ViewMode.raw, side: 1));
      await tester.pumpAndSettle();
      expect(find.text('校正'), findsOneWidget);
      await tester.tap(find.text('回到分屏'));
      await tester.pumpAndSettle();
      expect(mock.sent.last, (Command.view, ViewMode.split.index, 1));
    },
  );
  for (final size in [const Size(640, 320), const Size(1280, 720)]) {
    testWidgets('switch turns and camera type from the demo at $size', (
      tester,
    ) async {
      final mock = await launch(tester, size);
      final gear = size.width < 820 ? 'D' : 'P';
      mock.replace(Vehicle(ready: true, view: ViewMode.orbit, gear: gear));
      await tester.pumpAndSettle();
      await tester.tap(find.bySemanticsLabel('设置'));
      await tester.pumpAndSettle();
      await tester.tap(find.text('左转'));
      expect(mock.sent.last, (Command.turn, 1, 0));
      mock.replace(
        const Vehicle(
          ready: true,
          gear: 'D',
          view: ViewMode.split,
          side: 3,
          features: 32,
        ),
      );
      await tester.pumpAndSettle();
      expect(find.text('环视设置'), findsNothing);
      expect(find.text('左后方 3D'), findsOneWidget);
      expect(find.text('右侧摄像头'), findsNothing);
      await tester.tap(find.text('左侧摄像头'));
      expect(mock.sent.last, (Command.turnCamera, 1, 0));
      await tester.tap(find.text('右转'));
      expect(mock.sent.last, (Command.turn, 2, 0));
      mock.replace(
        const Vehicle(
          ready: true,
          gear: 'D',
          view: ViewMode.split,
          side: 1,
          features: 32 | 64,
          opacity: .35,
        ),
      );
      await tester.pumpAndSettle();
      expect(find.text('转向辅助 · 右侧影像'), findsOneWidget);
      expect(find.text('左侧摄像头'), findsNothing);
      expect(find.text('右侧摄像头'), findsOneWidget);
      await tester.tap(find.text('右后方 3D'));
      expect(mock.sent.last, (Command.turnCamera, 0, 0));
      await tester.tap(find.text('退出模拟'));
      expect(mock.sent.skip(mock.sent.length - 3), [
        (Command.turn, 0, 0),
        (Command.obstacle, 0, 0),
        (Command.gear, gear.codeUnitAt(0), 0),
      ]);
      expect(mock.sent.where((e) => e.$1 == Command.view), isEmpty);
      expect(tester.takeException(), isNull);
    });
  }

  testWidgets('demo signals can overlap without moving the gear controls', (
    tester,
  ) async {
    final mock = await launch(tester, const Size(1280, 720));
    await tester.tap(find.text('环视'));
    await tester.pumpAndSettle();
    final reverse = tester.getCenter(find.text('R'));
    await tester.tap(find.bySemanticsLabel('设置'));
    await tester.pumpAndSettle();
    await tester.tap(find.text('右侧预警'));
    await tester.pumpAndSettle();
    expect(mock.sent.last, (Command.obstacle, 1, .6));
    mock.replace(
      const Vehicle(
        ready: true,
        alert: true,
        distance: .6,
        view: ViewMode.split,
        side: 1,
      ),
    );
    await tester.pumpAndSettle();
    expect(tester.getCenter(find.text('R')), reverse);
    await tester.tapAt(reverse);
    expect(mock.sent.last, (Command.gear, 82, 0));
    mock.replace(
      const Vehicle(
        ready: true,
        gear: 'R',
        alert: true,
        distance: .6,
        view: ViewMode.split,
        side: 2,
      ),
    );
    await tester.pumpAndSettle();
    expect(find.text('鸟瞰 / 后视'), findsOneWidget);
    expect(find.textContaining('障碍物预警'), findsOneWidget);
    await tester.tap(find.text('退出模拟'));
    expect(mock.sent.skip(mock.sent.length - 2), [
      (Command.obstacle, 0, 0),
      (Command.gear, 80, 0),
    ]);
  });

  testWidgets('reverse takes precedence over an open drawer', (tester) async {
    final mock = await launch(tester, const Size(890, 400));
    await tester.tap(find.text('22.0°'));
    await tester.pumpAndSettle();
    expect(find.text('双区空调  ·  模拟'), findsOneWidget);
    await tester.tap(find.text('SYNC'));
    await tester.pumpAndSettle();
    expect(find.text('23.0°'), findsNothing);
    mock.replace(
      const Vehicle(ready: true, gear: 'R', side: 2, view: ViewMode.split),
    );
    await tester.pumpAndSettle();
    expect(find.text('双区空调  ·  模拟'), findsNothing);
    expect(find.text('倒车 · 后方影像'), findsOneWidget);
  });
  testWidgets('do not expose playback while moving', (tester) async {
    final mock = await launch(tester, const Size(1280, 720));
    mock.replace(
      const Vehicle(
        ready: true,
        gear: 'D',
        speed: 15,
        clips: 3,
        features: 4,
        source: Source.stream,
      ),
    );
    await tester.pumpAndSettle();
    await tester.tap(find.text('记录仪'));
    await tester.pumpAndSettle();
    expect(find.text('请停车并切换至 P 挡后回放'), findsOneWidget);
    expect(find.text('最新录像'), findsNothing);
    await tester.tap(find.text('开始录制'));
    expect(mock.sent.last, (Command.record, 1, 0));
  });
  testWidgets('offline state, replay controls and narrow panel layout', (
    tester,
  ) async {
    final mock = await launch(tester, const Size(640, 320));
    mock.replace(
      const Vehicle(
        ready: true,
        source: Source.offline,
        view: ViewMode.orbit,
        error: 'Camera timeout',
      ),
    );
    await tester.pumpAndSettle();
    expect(find.text('Camera timeout'), findsOneWidget);
    mock.replace(
      const Vehicle(
        ready: true,
        view: ViewMode.replay,
        side: 4,
        playing: true,
        duration: 5,
        position: 2,
      ),
    );
    await tester.pumpAndSettle();
    await tester.tap(find.text('右'));
    expect(mock.sent.last, (Command.view, 9, 1));
    expect(tester.takeException(), isNull);
  });

  for (final size in [
    const Size(1280, 720),
    const Size(890, 400),
    const Size(640, 320),
  ]) {
    testWidgets('underbody stays reachable in parking views at $size', (
      tester,
    ) async {
      final mock = await launch(tester, size);
      final toggle = find.text('透明底盘');
      for (final mode in [
        ViewMode.orbit,
        ViewMode.bird,
        ViewMode.split,
        ViewMode.frontWheels,
        ViewMode.rearWheels,
      ]) {
        mock.replace(Vehicle(ready: true, view: mode));
        await tester.pumpAndSettle();
        expect(toggle, findsOneWidget);
        await tester.tap(toggle);
        expect(mock.sent.last, (Command.opacity, .35, 0));
        mock.replace(Vehicle(ready: true, view: mode, opacity: .35));
        await tester.pumpAndSettle();
        expect(find.text('车身预览'), findsOneWidget);
        await tester.tap(toggle);
        expect(mock.sent.last, (Command.opacity, 1, 0));
      }
      mock.replace(const Vehicle(ready: true, view: ViewMode.quad));
      await tester.pumpAndSettle();
      expect(toggle, findsNothing);
      expect(tester.takeException(), isNull);
    });
  }

  testWidgets('underbody distinguishes waiting, coverage, reverse and loss', (
    tester,
  ) async {
    final mock = await launch(tester, const Size(640, 320));
    final toggle = find.text('透明底盘');
    Future<void> input(
      Source source, {
      double opacity = 1,
      double coverage = 0,
      bool reverse = false,
    }) async {
      mock.replace(
        Vehicle(
          ready: true,
          source: source,
          view: reverse ? ViewMode.split : ViewMode.bird,
          gear: reverse ? 'R' : 'D',
          opacity: opacity,
          features: coverage > 0 ? 2 : 0,
          coverage: coverage,
        ),
      );
      await tester.pumpAndSettle();
    }

    await input(Source.file);
    await tester.tap(toggle);
    expect(mock.sent.last, (Command.opacity, .35, 0));
    await input(Source.file, opacity: .35);
    expect(find.text('待观测'), findsOneWidget);
    expect(find.text('车身预览'), findsNothing);
    await input(Source.stream, opacity: .55, coverage: .72, reverse: true);
    expect(find.text('覆盖 72%'), findsOneWidget);
    expect(find.text('倒车 · 后方影像'), findsOneWidget);
    await tester.tap(toggle);
    expect(mock.sent.last, (Command.opacity, 1, 0));
    await input(Source.stream, reverse: true);
    await tester.tap(toggle);
    expect(mock.sent.last, (Command.opacity, .55, 0));
    await input(Source.offline, opacity: .55);
    expect(find.text('覆盖 72%'), findsNothing);
    expect(find.text('影像未就绪'), findsOneWidget);
    mock.sent.clear();
    await tester.tap(toggle);
    expect(mock.sent, isEmpty);
  });

  testWidgets('static preview opacity is adjustable in compact settings', (
    tester,
  ) async {
    final mock = await launch(tester, const Size(640, 320));
    mock.replace(const Vehicle(ready: true, view: ViewMode.orbit));
    await tester.pumpAndSettle();
    await tester.tap(find.bySemanticsLabel('设置'));
    await tester.pumpAndSettle();
    expect(find.text('透明底盘 · 车身预览'), findsOneWidget);
    await tester.tap(find.byType(Slider));
    expect(mock.sent.last.$1, Command.opacity);
    expect(mock.sent.last.$2, closeTo(.5, .02));
    final slider = tester.widget<Slider>(find.byType(Slider));
    expect(slider.min, 0);
    slider.onChanged!(0);
    expect(mock.sent.last, (Command.opacity, 0, 0));
    expect(tester.takeException(), isNull);
  });
}
