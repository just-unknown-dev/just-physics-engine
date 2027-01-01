// Jolt in a browser: what differs from native platforms is that it has to be
// loaded first. `flutter test --platform chrome test/physics_3d` runs this and
// every other 3-D test there (add `--wasm` for Dart as WebAssembly). On Windows
// Flutter 3.50.4 starts no test in Chrome at all (its server answers 404 for
// CanvasKit); CONTRIBUTING.md says what to do instead.
@TestOn('browser')
library;

import 'package:flutter_test/flutter_test.dart';
import 'package:just_physics_engine/physics_3d.dart';

void main() {
  test('3-D physics can run here, but not before it is loaded', () async {
    expect(PhysicsEngineFactory.supports3D, isTrue);
    expect(PhysicsEngineFactory.unavailable3DReason, isNull);
    expect(
      PhysicsEngineFactory.create3D,
      throwsA(
        isA<Physics3DUnsupportedError>().having(
          (e) => e.message,
          'message',
          contains('not loaded'),
        ),
      ),
    );

    expect(await PhysicsEngineFactory.load3D(), isNull);
    expect(PhysicsEngineFactory.create3D().name, 'jolt');
    expect(JoltPhysicsEngine().joltVersion, '5.6.0');
  });
}
