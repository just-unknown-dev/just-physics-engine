// Above both dimensions: the one file that imports each. Native by default
// (what the analyzer and the API docs see); the web's stubs where there is
// no dart:ffi.
import 'physics_2d/box2d/create_physics_2d_engine.dart'
    if (dart.library.js_interop) 'physics_2d/box2d/create_physics_2d_engine_stub.dart';
import 'physics_2d/physics_2d_engine.dart';
import 'physics_3d/jolt/jolt_physics_engine.dart';
import 'physics_3d/physics_3d_engine.dart';

/// The platform's physics engines.
///
/// [create2D] gives the 2-D engine: `Box2DPhysicsEngine` (Box2D v3.2 through
/// just_box_2d) on native platforms, which falls back to the pure-Dart
/// engine where the library is not built, and the pure-Dart [Physics2DEngine]
/// on the web. [create3D] gives the 3-D engine, Jolt Physics, where it can
/// run; [supports3D] and [unavailable3DReason] ask first, and [load3D]
/// makes it ready on the web.
///
/// `package:just_physics_engine/physics_3d.dart` exports this class too, for
/// its 3-D members; [create2D]'s [Physics2DEngine] is in
/// `package:just_physics_engine/just_physics_engine.dart`.
///
/// ```dart
/// final physics = PhysicsEngineFactory.create2D()..initialize();
/// ```
abstract final class PhysicsEngineFactory {
  /// The platform's 2-D physics engine; call [Physics2DEngine.initialize]
  /// before adding bodies.
  static Physics2DEngine create2D() => createPhysics2DEngine();

  /// The platform's 3-D physics engine: Jolt Physics, through just_jolt, its
  /// job system started with [workerThreads] threads (below 0: cores minus
  /// one; the first engine started decides).
  ///
  /// Throws a [Physics3DUnsupportedError] where it cannot run: a 32-bit
  /// Android ABI, an app whose pubspec does not ask for Jolt to be built
  /// (`hooks: user_defines: just_jolt: build: true`), a browser without
  /// WebAssembly SIMD, or the web before [load3D] is done. Nothing 3-D is in
  /// an app that never calls it.
  static Physics3DEngine create3D({int workerThreads = -1}) {
    final engine = JoltPhysicsEngine(workerThreads: workerThreads);
    final reason = engine.unavailableReason;
    if (reason != null) throw Physics3DUnsupportedError(reason);
    return engine;
  }

  /// Makes the 3-D engine ready, whatever the platform needs for that; call
  /// it before the first [create3D]. On the web it loads Jolt, about 0.4 MB
  /// over the network, from the app's assets; elsewhere Jolt is in the app,
  /// and this only starts it, with [workerThreads] threads.
  ///
  /// Null when it is ready, otherwise why it is not.
  static Future<String?> load3D({int workerThreads = -1}) =>
      JoltPhysicsEngine.load(workerThreads: workerThreads);

  /// Why 3-D physics cannot run here, or null when it can: then [create3D]
  /// works, on the web once [load3D] is done.
  ///
  /// Finding out starts Jolt where it can run, with the default job system
  /// (cores minus one threads): call [create3D] first when the thread count
  /// matters.
  static String? get unavailable3DReason => JoltPhysicsEngine.unsupportedReason;

  /// Whether 3-D physics can run here (see [unavailable3DReason]).
  static bool get supports3D => unavailable3DReason == null;
}
