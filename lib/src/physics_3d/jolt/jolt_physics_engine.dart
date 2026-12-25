import 'package:flutter/services.dart' show rootBundle;
import 'package:just_jolt/ffi.dart';

import '../physics_3d_engine.dart';
import '../physics_3d_settings.dart';
import 'jolt_world.dart';

/// Jolt Physics (through just_jolt) as a [Physics3DEngine].
///
/// `PhysicsEngineFactory.create3D()` makes one and throws when it cannot
/// run. Where it cannot — a 32-bit Android ABI, an app whose pubspec did not
/// ask for Jolt to be built, the web before [load] is done —
/// [unavailableReason] says why.
///
/// All worlds share one job system for the whole process, with
/// [workerThreads] threads (cores minus one by default; the first engine
/// started decides; on the web there is one). Contacts bounce as much as the
/// less bouncy of their two bodies, as in the 2-D engines.
final class JoltPhysicsEngine implements Physics3DEngine {
  /// An engine whose job system has [workerThreads] threads; below 0 is
  /// "cores minus one".
  JoltPhysicsEngine({this.workerThreads = -1});

  /// Threads in the process-wide job system, if this engine starts it.
  final int workerThreads;

  /// Makes Jolt ready, with [workerThreads] threads: on the web that loads
  /// it from the app's assets, elsewhere it is in the app. Null when it is
  /// ready, otherwise why it is not.
  static Future<String?> load({int workerThreads = -1}) => Jolt.load(
    read: () async {
      final file = await rootBundle.load(Jolt.webLibrary);
      return file.buffer.asUint8List(file.offsetInBytes, file.lengthInBytes);
    },
    workerThreads: workerThreads,
  );

  /// Why Jolt can never run here, or null when it can (on the web, once it
  /// is loaded). Finding out starts it on native platforms.
  static String? get unsupportedReason => Jolt.unsupportedReason;

  @override
  String get name => 'jolt';

  @override
  String? get unavailableReason => Jolt.start(workerThreads: workerThreads);

  /// Jolt's version, `major.minor.patch`; null when it is not available.
  /// Like everything here, it starts Jolt with [workerThreads] threads.
  String? get joltVersion => unavailableReason == null ? Jolt.version : null;

  @override
  Physics3DWorld createWorld(Physics3DWorldSettings settings) {
    final reason = unavailableReason;
    if (reason != null) throw Physics3DUnsupportedError(reason);
    return JoltWorld(settings);
  }

  @override
  void destroyAll() {
    if (unavailableReason == null) Jolt.destroyAll();
    JoltWorld.forgetAll();
  }

  /// How many native worlds are alive in this process (for leak checks).
  int get liveWorlds => unavailableReason == null ? Jolt.liveWorlds : 0;
}
