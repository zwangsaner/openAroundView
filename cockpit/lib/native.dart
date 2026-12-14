import 'dart:async';
import 'dart:convert';
import 'dart:ffi';

import 'package:ffi/ffi.dart';
import 'package:flutter/services.dart';
import 'package:flutter_riverpod/flutter_riverpod.dart';

// Matches src/bindings/osv_api.h. No native storage escapes the snapshot call.
enum ViewMode {
  home,
  orbit,
  bird,
  frontWheels,
  rearWheels,
  camera,
  wide,
  raw,
  quad,
  replay,
  split,
}

enum Command {
  view,
  drag,
  zoom,
  reset,
  capture,
  opacity,
  guides,
  theme,
  record,
  clip,
  seek,
  play,
  gear,
  inertia,
  finish,
  obstacle,
  turn,
  turnCamera,
}

enum Source { demo, connecting, stream, offline, file }

final class _State extends Struct {
  @Uint32()
  external int abi;
  @Uint32()
  external int size;
  @Uint64()
  external int frame;
  @Uint64()
  external int exposure;
  @Uint64()
  external int rendered;
  @Array(8)
  external Array<Uint32> signal;
  @Array(4)
  external Array<Float> motion;
  @Array(4)
  external Array<Uint32> recorder;
  @Array(6)
  external Array<Float> camera;
  @Array(4)
  external Array<Uint32> flags;
  @Array(192)
  external Array<Uint8> message;
  @Array(96)
  external Array<Uint8> clipName;
}

String _read(Array<Uint8> data, int size) => utf8.decode([
  for (int i = 0; i < size && data[i] != 0; i++) data[i],
], allowMalformed: true);

class Vehicle {
  const Vehicle({
    this.texture = -1,
    this.playbackTexture = -1,
    this.ready = false,
    this.error = '',
    this.features = 0,
    this.view = ViewMode.home,
    this.source = Source.demo,
    this.gear = 'P',
    this.speed = 0,
    this.alert = false,
    this.distance = -1,
    this.capture = 0,
    this.night = false,
    this.scale = 1,
    this.opacity = 1,
    this.coverage = 0,
    this.guides = true,
    this.recording = false,
    this.clips = 0,
    this.clip = 0,
    this.position = 0,
    this.duration = 0,
    this.playing = false,
    this.name = '',
    this.side = 0,
    this.frame = 0,
    this.steering = 0,
  });
  final int texture,
      playbackTexture,
      features,
      capture,
      clips,
      clip,
      side,
      frame;
  final String error, gear, name;
  final double speed,
      distance,
      scale,
      opacity,
      coverage,
      position,
      duration,
      steering;
  final bool ready, alert, night, guides, recording, playing;
  final ViewMode view;
  final Source source;

  bool get showroom => home && features & 1 != 0;
  bool get detail => showroom && scale > 1.06;
  bool get home => view == ViewMode.home;
  bool get turnAssist => features & 32 != 0;
  bool get turnCamera => features & 64 != 0;
  bool get priority => gear == 'R' || alert || turnAssist;
  bool get parked => gear == 'P' && speed.abs() < .1 && !priority;
  bool get canRecord => features & 4 != 0;
  bool get history => features & 2 != 0;
  bool get available => source != Source.connecting && source != Source.offline;
  bool get demo => source == Source.demo;
  bool get supportsUnderbody => switch (view) {
    ViewMode.orbit ||
    ViewMode.bird ||
    ViewMode.split ||
    ViewMode.frontWheels ||
    ViewMode.rearWheels => true,
    _ => false,
  };
  bool get underbodyOn => opacity < 1;
  bool get canAdjustUnderbody => ready && available;

  String get underbodyStatus {
    if (!canAdjustUnderbody) return '影像未就绪';
    if (demo) return '车身预览';
    if (gear == '—') return '等待车身信号';
    if (!history) return '待观测';
    return '覆盖 ${(100 * coverage).round()}%';
  }

  factory Vehicle._readState(int id, int playbackId, _State s) {
    final a = s.signal, m = s.motion, r = s.recorder, c = s.camera;
    return Vehicle(
      texture: id,
      playbackTexture: playbackId,
      ready: s.rendered > 0,
      error: _read(s.message, 192),
      features: a[0],
      source: Source.values[a[1]],
      view: ViewMode.values[a[2]],
      side: a[3],
      capture: a[4],
      gear: a[6] != 0 ? String.fromCharCode(a[5]) : '—',
      alert: a[7] != 0,
      speed: m[0],
      steering: m[1],
      distance: m[2],
      coverage: m[3],
      recording: r[0] != 0,
      clips: r[1],
      clip: r[2],
      playing: r[3] != 0,
      position: c[0],
      duration: c[1],
      scale: c[4],
      opacity: c[5],
      guides: s.flags[0] != 0,
      night: s.flags[1] != 0,
      name: _read(s.clipName, 96),
      frame: s.frame,
    );
  }
}

final sessionProvider = NotifierProvider<Session, Vehicle>(Session.new);

class Session extends Notifier<Vehicle> {
  // The external texture repaints independently. A yaw-only frame should
  // not rebuild the dashboard, its blur filters, or the gesture recognizers.
  @override
  bool updateShouldNotify(Vehicle previous, Vehicle next) =>
      previous.texture != next.texture ||
      previous.playbackTexture != next.playbackTexture ||
      previous.ready != next.ready ||
      previous.error != next.error ||
      previous.features != next.features ||
      previous.view != next.view ||
      previous.source != next.source ||
      previous.gear != next.gear ||
      previous.speed != next.speed ||
      previous.alert != next.alert ||
      previous.distance != next.distance ||
      previous.capture != next.capture ||
      previous.night != next.night ||
      previous.scale != next.scale ||
      previous.opacity != next.opacity ||
      previous.coverage != next.coverage ||
      previous.guides != next.guides ||
      previous.recording != next.recording ||
      previous.clips != next.clips ||
      previous.clip != next.clip ||
      previous.position != next.position ||
      previous.duration != next.duration ||
      previous.playing != next.playing ||
      previous.name != next.name ||
      previous.side != next.side ||
      previous.frame != next.frame ||
      previous.steering != next.steering;

  static const _host = MethodChannel('osv/host');
  late final DynamicLibrary _lib;
  late final int Function(Pointer<Void>, Pointer<_State>, int) _readState;
  late final int Function(Pointer<Void>, int, double, double) _send;
  Pointer<Void> _runtime = nullptr;
  Timer? _timer;
  @override
  Vehicle build() {
    unawaited(_start());
    return const Vehicle();
  }

  Future<void> _start() async {
    try {
      final data = await _host.invokeListMethod<int>('start');
      if (!ref.mounted) return;
      if (data == null || data.length < 2 || data[1] == 0) {
        throw StateError('Missing runtime');
      }
      _lib = DynamicLibrary.open('libosv_bridge.so');
      final version = _lib.lookupFunction<Uint32 Function(), int Function()>(
        'osv_version',
      );
      if (version() != 1) throw StateError('Incompatible OSV ABI');
      _readState = _lib
          .lookupFunction<
            Int32 Function(Pointer<Void>, Pointer<_State>, Uint32),
            int Function(Pointer<Void>, Pointer<_State>, int)
          >('osv_snapshot');
      _send = _lib
          .lookupFunction<
            Int32 Function(Pointer<Void>, Uint32, Double, Double),
            int Function(Pointer<Void>, int, double, double)
          >('osv_command');
      _runtime = Pointer.fromAddress(data[1]);
      final buffer = calloc<_State>();
      ref.onDispose(() {
        _timer?.cancel();
        _runtime = nullptr;
        calloc.free(buffer);
      });
      void sync() {
        if (_readState(_runtime, buffer, sizeOf<_State>()) != 1 ||
            buffer.ref.size != sizeOf<_State>() ||
            buffer.ref.abi != 1) {
          _timer?.cancel();
          state = const Vehicle(error: '原生接口版本或结构尺寸不匹配');
          return;
        }
        final s = buffer.ref;
        if (state.texture != data[0] ||
            s.rendered != _last ||
            s.message[0] != 0) {
          _last = s.rendered;
          state = Vehicle._readState(
            data[0],
            data.length == 3 ? data[2] : -1,
            s,
          );
        }
      }

      _timer = Timer.periodic(const Duration(milliseconds: 33), (_) => sync());
      sync();
    } catch (e) {
      if (ref.mounted) state = Vehicle(error: e.toString());
    }
  }

  int _last = -1;
  void send(Command command, [num a = 0, num b = 0]) {
    if (_runtime != nullptr) {
      _send(_runtime, command.index, a.toDouble(), b.toDouble());
    }
  }

  void show(ViewMode view, [int side = 0]) =>
      send(Command.view, view.index, side);
}
