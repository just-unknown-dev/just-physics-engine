// Vehicles, the same on Jolt and on the fake engine other packages' tests
// stand on: a car is made on a dynamic body only, once; a forward input
// drives it along its forward; its state and wheels read back; it goes
// with its body and its world, and a destroyed vehicle leaves a plain body.
// On Jolt it also stands on its wheels, steers and brakes.

import 'package:flutter_test/flutter_test.dart';
import 'package:just_physics_engine/physics_3d.dart';
import 'package:just_physics_engine/testing.dart';

const _dt = 1 / 60;

/// Four wheels on a 1.8 x 0.5 x 4 m body facing -Z, -Y up: its right is -X.
Vehicle3DSettings _car({double comY = 0}) => Vehicle3DSettings(
  centerOfMassOffset: Vector3(0, comY, 0),
  maxPitchRollAngle: 1,
  wheels: [
    for (var i = 0; i < 4; i++)
      VehicleWheel3DSettings(
        position: Vector3(i.isEven ? 0.9 : -0.9, 0, i < 2 ? -1.4 : 1.4),
        radius: 0.35,
        width: 0.25,
        suspensionMinLength: 0.3,
        suspensionMaxLength: 0.5,
        maxSteerAngle: i < 2 ? 0.6 : 0,
        driven: i >= 2,
        maxHandBrakeTorque: i < 2 ? 0 : 4000,
      ),
  ],
);

void main() {
  setUpAll(() async => expect(await PhysicsEngineFactory.load3D(), isNull));

  for (final (name, make) in <(String, Physics3DEngine Function())>[
    ('jolt', PhysicsEngineFactory.create3D),
    ('fake', FakePhysics3DEngine.new),
  ]) {
    final jolt = name == 'jolt';
    group(name, () {
      late Physics3DEngine engine;
      setUp(() => engine = make());

      Physics3DWorld world() {
        final w = engine.createWorld(Physics3DWorldSettings());
        addTearDown(w.dispose);
        // The ground: its top at y = 0 (+Y is down).
        w.createBody(
          const Box3DShape(100, 0.5, 100),
          Body3DSettings(
            type: Body3DType.static,
            position: Vector3(0, 0.5, 0),
            friction: 1,
          ),
        );
        return w;
      }

      int carBody(Physics3DWorld w, {Body3DType type = Body3DType.dynamic}) =>
          w.createBody(
            const Box3DShape(0.9, 0.25, 2),
            Body3DSettings(
              type: type,
              position: Vector3(0, -1, 0),
              mass: 1200,
            ),
          );

      Vector3 placeOf(Physics3DWorld w, int body) {
        final poses = Body3DPoses();
        w.readBodies([body], poses);
        final out = Vector3.zero();
        poses.positionInto(0, out);
        return out;
      }

      test('made on a dynamic body only, once', () {
        final w = world();
        final body = carBody(w);
        final vehicle = w.createVehicle(body, _car());
        expect(vehicle, isNot(0));
        expect(w.isVehicle(vehicle), isTrue);
        expect(w.vehicleBody(vehicle), body);
        expect(w.createVehicle(body, _car()), 0, reason: 'a vehicle already');
        expect(
          w.createVehicle(carBody(w, type: Body3DType.kinematic), _car()),
          0,
        );
        expect(w.createVehicle(carBody(w), Vehicle3DSettings(wheels: [])), 0);
        expect(
          w.createVehicle(
            carBody(w),
            Vehicle3DSettings(
              wheels: [VehicleWheel3DSettings()],
              gearRatios: const [],
            ),
          ),
          0,
        );
        expect(w.createVehicle(0, _car()), 0);
      });

      test('a forward input drives it along its forward', () {
        final w = world();
        final body = carBody(w);
        final vehicle = w.createVehicle(body, _car());
        for (var i = 0; i < 60; i++) {
          w.step(_dt);
        }
        final start = placeOf(w, body);
        for (var i = 0; i < 180; i++) {
          w.setVehicleInput(vehicle, forward: 1);
          w.step(_dt);
        }
        final state = Vehicle3DState();
        w.readVehicle(vehicle, state);
        expect(state.forwardSpeed, greaterThan(3));
        expect(state.gear, greaterThanOrEqualTo(1));
        final now = placeOf(w, body);
        expect(now.z, lessThan(start.z - 3), reason: 'forward is -Z');
        expect((now.x - start.x).abs(), lessThan(1));
      });

      test('its state and wheels read back', () {
        final w = world();
        final body = carBody(w);
        final vehicle = w.createVehicle(body, _car());
        for (var i = 0; i < 90; i++) {
          w.step(_dt);
        }
        final state = Vehicle3DState();
        w.readVehicle(vehicle, state);
        expect(state.wheels, hasLength(4));
        expect(state.rpm, greaterThan(0));
        final car = placeOf(w, body);
        for (final wheel in state.wheels) {
          expect((wheel.position.x - car.x).abs(), closeTo(0.9, 0.05));
          expect(wheel.position.y, greaterThan(car.y), reason: 'below it');
          expect(wheel.rotation.length, closeTo(1, 1e-3));
        }
        if (jolt) {
          expect(state.wheelsOnGround, 4);
          for (final wheel in state.wheels) {
            expect(wheel.hasContact, isTrue);
            expect(wheel.contactNormal.y, lessThan(-0.9));
            expect(wheel.position.y, closeTo(-0.35, 0.08));
          }
        }
      });

      test('it goes with its body and its world', () {
        final w = world();
        final body = carBody(w);
        final vehicle = w.createVehicle(body, _car());
        w.destroyBody(body);
        expect(w.isVehicle(vehicle), isFalse);
        expect(w.vehicleBody(vehicle), 0);
        w.setVehicleInput(vehicle, forward: 1);
        w.destroyVehicle(vehicle);
        final state = Vehicle3DState()..resize(4);
        w.readVehicle(vehicle, state);
        expect(state.wheels, isEmpty);
        w.step(_dt);

        final other = engine.createWorld(Physics3DWorldSettings());
        final again = other.createVehicle(carBody(other), _car());
        other.dispose();
        expect(other.isVehicle(again), isFalse);
      });

      test('a destroyed vehicle leaves a plain body', () {
        final w = world();
        final body = carBody(w);
        final vehicle = w.createVehicle(body, _car(comY: 0.3));
        w.destroyVehicle(vehicle);
        expect(w.isVehicle(vehicle), isFalse);
        expect(w.isBody(body), isTrue);
        expect(w.createVehicle(body, _car()), isNot(0), reason: 'again');
      });

      if (jolt) {
        test('steering right turns it to its right; brakes stop it', () {
          final w = world();
          final body = carBody(w);
          final vehicle = w.createVehicle(body, _car(comY: 0.2));
          for (var i = 0; i < 60; i++) {
            w.step(_dt);
          }
          final start = placeOf(w, body);
          for (var i = 0; i < 150; i++) {
            w.setVehicleInput(vehicle, forward: 0.7, right: 1);
            w.step(_dt);
          }
          final state = Vehicle3DState();
          w.readVehicle(vehicle, state);
          expect(state.wheels[0].steerAngle, isNot(0));
          expect(placeOf(w, body).x, lessThan(start.x - 1), reason: '-X');

          for (var i = 0; i < 240; i++) {
            w.setVehicleInput(vehicle, brake: 1);
            w.step(_dt);
          }
          w.readVehicle(vehicle, state);
          expect(state.forwardSpeed.abs(), lessThan(0.5));
          w.resetVehicle(vehicle);
          w.readVehicle(vehicle, state);
          expect(state.rpm, closeTo(1000, 1));
        });
      }
    });
  }
}
