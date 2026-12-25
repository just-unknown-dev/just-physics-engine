import 'dart:typed_data';

import 'package:just_dart/just_dart.dart';

import 'physics_3d_results.dart';
import 'physics_3d_settings.dart';
import 'shape_3d.dart';

/// A 3-D physics engine: makes [Physics3DWorld]s.
///
/// `PhysicsEngineFactory.create3D` gives the platform's (`JoltPhysicsEngine`,
/// Jolt Physics through just_jolt); `package:just_physics_engine/testing.dart`
/// has a simple one for tests. Whoever holds the worlds never needs to know
/// which.
///
/// Units are metres, seconds and radians; +Y is down, so gravity is
/// usually (0, +9.81, 0).
abstract interface class Physics3DEngine {
  /// A short name for logs: `jolt`, `fake`.
  String get name;

  /// Why this engine cannot run here (a native library not in the build, or,
  /// on the web, not loaded yet), or null when it can.
  String? get unavailableReason;

  /// Makes a world. Throws a [Physics3DUnsupportedError] saying why when
  /// [unavailableReason] is not null.
  Physics3DWorld createWorld(Physics3DWorldSettings settings);

  /// Destroys every world this engine made in this process, whoever made
  /// it — for a hot restart, when the Dart objects that owned them are gone
  /// but native memory is not. A world still held reads as disposed.
  void destroyAll();
}

/// 3-D physics cannot run here: a 32-bit Android ABI, an app that did not ask
/// for Jolt to be built, a browser without WebAssembly SIMD, or the web before
/// Jolt is loaded. [message] says which, and what to change when something can
/// be.
final class Physics3DUnsupportedError extends UnsupportedError {
  /// An error saying [reason].
  Physics3DUnsupportedError(String reason)
    : super('3D physics is not available: $reason');
}

/// One simulation: bodies, joints, ragdolls, vehicles and characters that
/// see each other.
///
/// Bodies, joints and characters are plain `int` handles. Every method
/// accepts dead ones, and ones from another world, and does nothing with
/// them, so gameplay code never crashes on a body something else destroyed.
/// 0 is never a handle. A handle can come back for a new body once its own
/// was destroyed (Jolt reuses a body's id after 256 bodies have used its
/// slot), so forget a handle when you destroy what it names.
abstract interface class Physics3DWorld {
  /// Whether [dispose] was called.
  bool get isDisposed;

  /// Destroys the world and everything in it. Safe to call twice.
  void dispose();

  /// Gravity, m/s². Setting it wakes nothing; bodies at rest stay asleep.
  Vector3 get gravity;
  set gravity(Vector3 value);

  /// How many bodies it holds.
  int get bodyCount;

  /// The collision grid it uses now: 16 rows, as
  /// [Physics3DWorldSettings.layerMasks] gives them.
  List<int> get layerMasks;

  /// Replaces the collision grid: [masks] as
  /// [Physics3DWorldSettings.layerMasks] takes them (see
  /// [Physics3DWorldSettings.normalizeLayerMasks]). The next step judges
  /// every pair by it: every body that can move is woken, so pairs at rest
  /// are looked at again, and characters take their layer's new row. A grid
  /// equal to the current one does nothing.
  void setLayerMasks(List<int> masks);

  // ── Bodies ────────────────────────────────────────────────────────────

  /// Makes a body of [shape]; 0 when it cannot be made (a shape that is
  /// not [Shape3D.isValid], a mesh or a height field on a body that is not
  /// static, a layer outside 0–15, a full world).
  int createBody(Shape3D shape, Body3DSettings settings);

  /// Destroys [body] and every joint holding it. Only bodies [createBody]
  /// made: a character's body ([characterBody]) goes with its character.
  void destroyBody(int body);

  /// Whether [body] is a live body of this world.
  bool isBody(int body);

  /// Teleports [body]. Static bodies are moved this way; kinematic bodies
  /// should use [moveKinematic] so what they touch is carried along.
  void setBodyPose(
    int body,
    Vector3 position,
    Quaternion rotation, {
    bool wake = true,
  });

  /// Moves a kinematic [body] so it arrives at [position] and [rotation]
  /// after [dt] seconds, giving it the velocity that takes.
  void moveKinematic(
    int body,
    Vector3 position,
    Quaternion rotation,
    double dt,
  );

  /// Sets [body]'s velocity (m/s), waking it.
  void setLinearVelocity(int body, Vector3 velocity);

  /// Sets [body]'s spin (rad/s), waking it.
  void setAngularVelocity(int body, Vector3 velocity);

  /// Pushes [body] for the next step (N).
  void addForce(int body, Vector3 force);

  /// Turns [body] for the next step (N·m).
  void addTorque(int body, Vector3 torque);

  /// Changes [body]'s velocity at once (N·s).
  void addImpulse(int body, Vector3 impulse);

  /// Changes [body]'s spin at once (N·m·s).
  void addAngularImpulse(int body, Vector3 impulse);

  /// Sets [body]'s friction.
  void setFriction(int body, double friction);

  /// Sets [body]'s bounciness.
  void setRestitution(int body, double restitution);

  /// Sets how strongly gravity pulls [body].
  void setGravityFactor(int body, double factor);

  /// Moves [body] to another collision layer.
  void setLayer(int body, int layer);

  /// Switches [body]'s continuous collision on or off.
  void setMotionQuality(int body, Motion3DQuality quality);

  /// Wakes [body].
  void wake(int body);

  /// Whether [body] is awake.
  bool isAwake(int body);

  // ── Joints ────────────────────────────────────────────────────────────

  /// Joins [bodyA] to [bodyB], or to the world when [bodyB] is 0; 0 when
  /// it cannot be made. Both must be bodies [createBody] made, not a
  /// character's body.
  int createJoint(int bodyA, int bodyB, Joint3DSettings settings);

  /// Destroys [joint].
  void destroyJoint(int joint);

  /// Whether [joint] is a live joint of this world.
  bool isJoint(int joint);

  /// Turns [joint] on or off without destroying it.
  void setJointEnabled(int joint, bool enabled);

  /// Drives a hinge or slider [joint].
  void setJointMotor(int joint, Motor3DState state, double target);

  /// A hinge's angle (radians) or a slider's position (metres) — body A's,
  /// measured from body B (or the world) — the same quantity a position
  /// motor drives; 0 for other joints.
  double jointValue(int joint);

  // ── Ragdolls ──────────────────────────────────────────────────────────

  /// Makes a ragdoll of [parts] (each after the part it hangs from) as
  /// [settings] say, awake; 0 when it cannot be made. Each part is a body
  /// ([ragdollBody]) joined to its parent by a swing-twist joint; a part
  /// does not collide with its parent, nor with parts it overlaps as made.
  /// Its bodies go with it: [destroyBody] leaves them alone.
  int createRagdoll(List<Ragdoll3DPart> parts, Ragdoll3DSettings settings);

  /// Destroys [ragdoll] and its bodies.
  void destroyRagdoll(int ragdoll);

  /// Whether [ragdoll] is a live ragdoll of this world.
  bool isRagdoll(int ragdoll);

  /// How many parts [ragdoll] has; 0 for a dead one.
  int ragdollPartCount(int ragdoll);

  /// Part [part]'s body; 0 when out of range.
  int ragdollBody(int ragdoll, int part);

  /// Moves every part of [ragdoll] at once to [transforms] (seven floats a
  /// part: position, then rotation x y z w), moving at [velocities] (six a
  /// part: linear, then angular) or at rest.
  void setRagdollPose(
    int ragdoll,
    Float32List transforms, {
    Float32List? velocities,
  });

  /// Every part's position and rotation, seven floats a part, into [out];
  /// returns how many parts were read.
  int readRagdollPose(int ragdoll, Float32List out);

  /// Sets each part's velocities so it reaches [transforms] (seven floats a
  /// part) in [dt] seconds: a ragdoll led by a pose, not falling.
  void driveRagdoll(int ragdoll, Float32List transforms, double dt);

  /// Pushes part [part] of [ragdoll] by [impulse] (N s).
  void addRagdollImpulse(int ragdoll, int part, Vector3 impulse);

  // ── Vehicles ──────────────────────────────────────────────────────────

  /// Makes dynamic [body] a wheeled vehicle as [settings] say: wheels on
  /// suspension that feel the ground (sensors aside) on what its layer
  /// collides with, driven by an engine through a gearbox and differentials.
  /// 0 when it cannot be made: not a dynamic body [createBody] made, a
  /// vehicle already, no wheels or more than [Vehicle3DSettings.maxWheels],
  /// no gears or more than [Vehicle3DSettings.maxGears]. It goes with its
  /// body ([destroyBody]) and its world. Its body takes forces, impulses
  /// and poses as any body.
  int createVehicle(int body, Vehicle3DSettings settings);

  /// Removes [vehicle], leaving its body a plain body again (its own
  /// centre of mass back).
  void destroyVehicle(int vehicle);

  /// Whether [vehicle] is a live vehicle of this world.
  bool isVehicle(int vehicle);

  /// [vehicle]'s body, or 0.
  int vehicleBody(int vehicle);

  /// The driver's input until it is set again: [forward] -1 to 1 (below 0
  /// drives backwards; the gearbox picks reverse), [right] -1 to 1
  /// (steering), [brake] and [handBrake] 0 to 1. Any input wakes it.
  void setVehicleInput(
    int vehicle, {
    double forward = 0,
    double right = 0,
    double brake = 0,
    double handBrake = 0,
  });

  /// What [vehicle] is doing after the last step, wheels and where to draw
  /// them included, into [out]; a dead vehicle reads as [Vehicle3DState.clear].
  void readVehicle(int vehicle, Vehicle3DState out);

  /// Stops [vehicle]'s engine and wheels spinning and clears its input: for
  /// a vehicle put back on the road ([setBodyPose]).
  void resetVehicle(int vehicle);

  // ── Characters ────────────────────────────────────────────────────────

  /// Makes a character whose feet are at [position]; 0 when it cannot be
  /// made.
  int createCharacter(Character3DSettings settings, Vector3 position);

  /// Destroys [character].
  void destroyCharacter(int character);

  /// Whether [character] is a live character of this world.
  bool isCharacter(int character);

  /// The body that stands in for [character] (see
  /// [Character3DSettings.innerBody]), or 0.
  int characterBody(int character);

  /// Moves [character] for one update at [velocity]: it slides along walls,
  /// keeps to the floor ([stepDown], pointing down; zero to turn off) and
  /// climbs steps up to [stepUp] (pointing up; zero to turn off). Writes
  /// where it ended up into [out].
  void moveCharacter(
    int character,
    double dt,
    Vector3 velocity,
    Character3DState out, {
    required Vector3 stepDown,
    required Vector3 stepUp,
  });

  /// Reads [character]'s state into [out] without moving it; a dead
  /// character reads as zeros, in the air.
  void characterState(int character, Character3DState out);

  /// Teleports [character]'s feet to [position].
  void setCharacterPosition(int character, Vector3 position);

  /// What [character] touched in its last update, into [out]: no object
  /// per contact.
  void readCharacterContacts(int character, Character3DContacts out);

  /// What [character] touched in its last update, as objects: one per
  /// contact, for code that runs rarely (see [readCharacterContacts]).
  List<Character3DContact> characterContacts(int character);

  // ── Stepping and reading back ─────────────────────────────────────────

  /// Advances the simulation by [dt] seconds, in [collisionSteps] passes
  /// (one per 1/60 s is plenty). Characters move in [moveCharacter], before
  /// it.
  void step(double dt, {int collisionSteps = 1});

  /// The bodies that moved in the last step — awake bodies, and those that
  /// fell asleep since the last read — into [out]. Static bodies and
  /// characters' bodies are left out.
  void readMovedBodies(Body3DPoses out);

  /// [bodies]' poses, in order, into [out]; dead ones read as zeros.
  void readBodies(List<int> bodies, Body3DPoses out);

  /// What happened since the last read, oldest first, into [out]: no
  /// object per event, for a read every step.
  void readEvents(Physics3DEvents out);

  /// What happened since the last read, oldest first, as objects: one per
  /// event, for tests and code that runs rarely (see [readEvents]).
  List<Physics3DEvent> drainEvents();

  // ── Queries ───────────────────────────────────────────────────────────

  /// Casts a ray from [origin] along [direction], whose length is the
  /// ray's. The closest hit, or every hit nearest first when [allHits].
  List<Query3DHit> raycast(
    Vector3 origin,
    Vector3 direction, {
    Query3DFilter filter = Query3DFilter.all,
    bool allHits = false,
  });

  /// Sweeps [shape] from [position] and [rotation] along [direction]. The
  /// closest hit, or every hit nearest first when [allHits].
  List<Query3DHit> shapeCast(
    Shape3D shape,
    Vector3 position,
    Quaternion rotation,
    Vector3 direction, {
    Query3DFilter filter = Query3DFilter.all,
    bool allHits = false,
  });

  /// The bodies [shape] at [position] and [rotation] overlaps, one hit
  /// each.
  List<Query3DHit> overlap(
    Shape3D shape,
    Vector3 position,
    Quaternion rotation, {
    Query3DFilter filter = Query3DFilter.all,
  });

  // ── Debugging ─────────────────────────────────────────────────────────

  /// Every body (and joint, when [joints]) as lines, seven floats each:
  /// x1 y1 z1 x2 y2 z2, then a colour (0xAARRGGBB) stored in the float's
  /// bits (read it with `ByteData.view(lines.buffer).getUint32(…, Endian.host)`).
  /// Null when the backend cannot draw (Jolt outside its dev flavour).
  Float32List? debugLines({bool joints = false});
}
