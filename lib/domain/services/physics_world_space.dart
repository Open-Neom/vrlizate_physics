import 'dart:math' as math;

import 'package:vector_math/vector_math.dart';

import '../../utils/constants/vr_physics_constants.dart';
import '../../utils/physics_validator.dart';
import '../models/physics_world_collider.dart';

/// Analytical raycast hit against a [PhysicsWorldCollider] in a [PhysicsWorldSpace].
final class PhysicsWorldRayHit {
  PhysicsWorldRayHit({
    required this.collider,
    required Vector3 point,
    required Vector3 normal,
    required this.distance,
  }) : point = point.clone(),
       normal = normal.clone();

  final PhysicsWorldCollider collider;
  final Vector3 point;
  final Vector3 normal;
  final double distance;
}

/// Result of stepping the player's eye pose through a [PhysicsWorldSpace].
final class PhysicsWorldStepResult {
  const PhysicsWorldStepResult({
    required this.eyePosition,
    required this.grounded,
    required this.enteredTriggers,
    required this.exitedTriggers,
  });

  final Vector3 eyePosition;
  final bool grounded;
  final List<String> enteredTriggers;
  final List<String> exitedTriggers;
}

/// Meter-scale kinematic character, trigger, and raycast space for `.vrlw` worlds.
///
/// Unlike [PhysicsCharacterSpace] (flat XZ rooms), [PhysicsWorldSpace] supports:
/// - Oriented boxes, spheres, cylinders, and capsules from `.vrlw` `prototypeColliders`,
/// - Smooth wall sliding, stair/platform step-up (`maxStepHeight`), gravity & jumping,
/// - Trigger collider enter/exit transitions, and
/// - Fast analytical raycasting and segment line-of-sight occlusion.
final class PhysicsWorldSpace {
  PhysicsWorldSpace({
    this.groundY = VrPhysicsConstants.defaultGroundY,
    this.eyeHeight = VrPhysicsConstants.defaultEyeHeightMeters,
    this.characterHeight = VrPhysicsConstants.defaultCharacterHeightMeters,
    this.bodyRadius = VrPhysicsConstants.defaultBodyRadius,
    this.maxStepHeight = VrPhysicsConstants.defaultMaxStepHeightMeters,
    this.gravityY = VrPhysicsConstants.defaultGravityY,
    this.jumpSpeed = VrPhysicsConstants.defaultJumpSpeedMetersPerSecond,
    this.maxMoveMeters = VrPhysicsConstants.defaultMaxMoveMeters,
    this.maxSubstepMeters = VrPhysicsConstants.defaultMaxSubstepMeters,
  }) {
    if (!groundY.isFinite ||
        !eyeHeight.isFinite ||
        eyeHeight <= 0.2 ||
        !characterHeight.isFinite ||
        characterHeight < eyeHeight ||
        !bodyRadius.isFinite ||
        bodyRadius <= 0 ||
        bodyRadius > VrPhysicsConstants.maxBodyRadius ||
        !maxStepHeight.isFinite ||
        maxStepHeight < 0 ||
        maxStepHeight >= characterHeight ||
        !gravityY.isFinite ||
        gravityY >= 0 ||
        !jumpSpeed.isFinite ||
        jumpSpeed < 0 ||
        !maxMoveMeters.isFinite ||
        maxMoveMeters <= 0 ||
        maxMoveMeters > 4.0 ||
        !maxSubstepMeters.isFinite ||
        maxSubstepMeters < VrPhysicsConstants.minSubstepMeters ||
        maxSubstepMeters > maxMoveMeters) {
      throw ArgumentError(VrPhysicsConstants.errCharacterSpaceBudget);
    }
  }

  final double groundY;
  final double eyeHeight;
  final double characterHeight;
  final double bodyRadius;
  final double maxStepHeight;
  final double gravityY;
  final double jumpSpeed;
  final double maxMoveMeters;
  final double maxSubstepMeters;

  final List<PhysicsWorldCollider> _solids = <PhysicsWorldCollider>[];
  final List<PhysicsWorldCollider> _triggers = <PhysicsWorldCollider>[];
  final Set<String> _activeTriggers = <String>{};

  double _verticalVelocity = 0.0;
  bool _grounded = true;

  List<PhysicsWorldCollider> get solids => List.unmodifiable(_solids);
  List<PhysicsWorldCollider> get triggers => List.unmodifiable(_triggers);
  Set<String> get activeTriggerIds => Set.unmodifiable(_activeTriggers);
  double get verticalVelocity => _verticalVelocity;
  bool get isGrounded => _grounded;

  /// Replaces the resident collider set when streaming chunks load/unload.
  void replaceColliders(Iterable<PhysicsWorldCollider> colliders) {
    final ids = <String>{};
    final nextSolids = <PhysicsWorldCollider>[];
    final nextTriggers = <PhysicsWorldCollider>[];
    for (final collider in colliders) {
      if (!ids.add(collider.id)) {
        throw ArgumentError(VrPhysicsConstants.errDuplicateWorldColliderId);
      }
      if (collider.isTrigger) {
        nextTriggers.add(collider);
      } else {
        nextSolids.add(collider);
      }
    }
    _solids
      ..clear()
      ..addAll(nextSolids);
    _triggers
      ..clear()
      ..addAll(nextTriggers);
    _activeTriggers.retainAll(ids);
  }

  /// Clears colliders and resets vertical velocity / trigger state.
  void clear() {
    _solids.clear();
    _triggers.clear();
    _activeTriggers.clear();
    _verticalVelocity = 0.0;
    _grounded = true;
  }

  /// Resets vertical motion state when teleporting or spawning in a new world.
  void resetCharacterState({bool grounded = true}) {
    _verticalVelocity = 0.0;
    _grounded = grounded;
    _activeTriggers.clear();
  }

  /// Resolves horizontal collision, step-up, gravity, cell bounds, and triggers.
  PhysicsWorldStepResult stepEyePosition({
    required Vector3 previousEye,
    required Vector3 desiredEye,
    required double dt,
    double? baseFloorY,
    bool applyGravity = true,
    bool jumpRequested = false,
    bool Function(double x, double z)? isCellValid,
  }) {
    if (!previousEye.x.isFinite ||
        !previousEye.y.isFinite ||
        !previousEye.z.isFinite) {
      final fallback = Vector3(0, (baseFloorY ?? groundY) + eyeHeight, 0);
      return PhysicsWorldStepResult(
        eyePosition: fallback,
        grounded: true,
        enteredTriggers: const [],
        exitedTriggers: const [],
      );
    }
    if (!desiredEye.x.isFinite ||
        !desiredEye.y.isFinite ||
        !desiredEye.z.isFinite) {
      return PhysicsWorldStepResult(
        eyePosition: previousEye.clone(),
        grounded: _grounded,
        enteredTriggers: const [],
        exitedTriggers: const [],
      );
    }

    final safeDt = dt.isFinite ? dt.clamp(0.0, 0.1) : 0.0;
    final floorBase = baseFloorY != null && baseFloorY.isFinite
        ? baseFloorY
        : groundY;

    var dx = desiredEye.x - previousEye.x;
    var dz = desiredEye.z - previousEye.z;
    final largest = math.max(dx.abs(), dz.abs());
    if (largest > 0) {
      final nx = dx / largest;
      final nz = dz / largest;
      final normLen = math.sqrt(nx * nx + nz * nz);
      if (largest > maxMoveMeters / normLen) {
        dx = nx * maxMoveMeters / normLen;
        dz = nz * maxMoveMeters / normLen;
      }
    }

    var x = previousEye.x;
    var z = previousEye.z;
    var footY = previousEye.y - eyeHeight;

    final steps = math.max(
      1,
      (math.max(dx.abs(), dz.abs()) / maxSubstepMeters).ceil(),
    );
    final stepX = dx / steps;
    final stepZ = dz / steps;

    for (var i = 0; i < steps; i++) {
      final prevSubX = x;
      final prevSubZ = z;
      x += stepX;
      z += stepZ;

      final resolved = _resolveHorizontalAt(x, z, footY);
      x = resolved.x;
      z = resolved.z;

      if (isCellValid != null && !isCellValid(x, z)) {
        // Try axis-aligned slide along cell boundary before reverting completely.
        if (isCellValid(x, prevSubZ)) {
          z = prevSubZ;
        } else if (isCellValid(prevSubX, z)) {
          x = prevSubX;
        } else {
          x = prevSubX;
          z = prevSubZ;
        }
      }
    }

    final supportY = _supportSurfaceY(x, z, footY, floorBase);
    if (!applyGravity) {
      // Preserve caller's vertical delta unless stepping up onto a solid prop.
      final desiredFootY = desiredEye.y - eyeHeight;
      footY = math.max(desiredFootY, supportY);
      _grounded = (footY - supportY).abs() <= 1e-3;
      _verticalVelocity = 0.0;
    } else {
      if (jumpRequested && _grounded && jumpSpeed > 0) {
        _verticalVelocity = jumpSpeed;
        _grounded = false;
      }
      if (_verticalVelocity <= 0 &&
          footY <= supportY + maxStepHeight &&
          supportY >= footY - 0.08) {
        footY = supportY;
        _verticalVelocity = 0.0;
        _grounded = true;
      } else if (safeDt > 0) {
        _verticalVelocity += gravityY * safeDt;
        footY += _verticalVelocity * safeDt;
        // Clamp against low ceilings above head.
        final ceilingY = _ceilingLimitY(x, z, footY);
        if (ceilingY != null && footY + characterHeight > ceilingY) {
          footY = math.max(supportY, ceilingY - characterHeight);
          if (_verticalVelocity > 0) _verticalVelocity = 0.0;
        }
        if (footY <= supportY) {
          footY = supportY;
          _verticalVelocity = 0.0;
          _grounded = true;
        } else {
          _grounded = false;
        }
      }
    }

    final triggers = _evaluateTriggers(x, z, footY);
    return PhysicsWorldStepResult(
      eyePosition: Vector3(x, footY + eyeHeight, z),
      grounded: _grounded,
      enteredTriggers: triggers.entered,
      exitedTriggers: triggers.exited,
    );
  }

  ({double x, double z}) _resolveHorizontalAt(
    double startX,
    double startZ,
    double footY,
  ) {
    if (_solids.isEmpty) return (x: startX, z: startZ);
    var x = startX;
    var z = startZ;
    // Obstacles whose top is at or below footY + maxStepHeight can be stepped on
    // rather than blocking horizontally, unless their ceiling would crush the head.
    final stepClearY = footY + maxStepHeight;
    final headY = footY + characterHeight;

    for (
      var iter = 0;
      iter < VrPhysicsConstants.maxHorizontalSolverIterations;
      iter++
    ) {
      var moved = false;
      for (var i = 0; i < _solids.length; i++) {
        final solid = _solids[i];
        if (solid.maxY <= stepClearY) continue;
        if (solid.minY >= headY) continue;
        final push = solid.resolveHorizontalPushOut(
          x: x,
          z: z,
          footY: stepClearY,
          headY: headY,
          bodyRadius: bodyRadius,
        );
        if (push != null && (push.dx != 0 || push.dz != 0)) {
          x += push.dx;
          z += push.dz;
          moved = true;
        }
      }
      if (!moved) break;
    }
    return (x: x, z: z);
  }

  double _supportSurfaceY(
    double x,
    double z,
    double currentFootY,
    double floorBase,
  ) {
    var support = floorBase;
    final maxClimbableTop = currentFootY + maxStepHeight + 1e-4;
    for (var i = 0; i < _solids.length; i++) {
      final solid = _solids[i];
      if (solid.maxY <= support || solid.maxY > maxClimbableTop) continue;
      if (solid.containsHorizontal(x, z, margin: bodyRadius * 0.75)) {
        // Ensure standing on top leaves headroom below any other solid.
        final candidateHeadY = solid.maxY + characterHeight;
        final blockedAbove = _solids.any(
          (other) =>
              !identical(other, solid) &&
              other.minY < candidateHeadY &&
              other.maxY > solid.maxY + 0.05 &&
              other.containsHorizontal(x, z, margin: bodyRadius * 0.5),
        );
        if (!blockedAbove) {
          support = solid.maxY;
        }
      }
    }
    return support;
  }

  double? _ceilingLimitY(double x, double z, double footY) {
    double? lowestCeiling;
    final currentHead = footY + characterHeight;
    for (var i = 0; i < _solids.length; i++) {
      final solid = _solids[i];
      if (solid.minY < footY + eyeHeight * 0.5) continue;
      if (solid.minY <= currentHead + 0.5 &&
          solid.containsHorizontal(x, z, margin: bodyRadius * 0.8)) {
        if (lowestCeiling == null || solid.minY < lowestCeiling) {
          lowestCeiling = solid.minY;
        }
      }
    }
    return lowestCeiling;
  }

  ({List<String> entered, List<String> exited}) _evaluateTriggers(
    double x,
    double z,
    double footY,
  ) {
    if (_triggers.isEmpty && _activeTriggers.isEmpty) {
      return (entered: const [], exited: const []);
    }
    final headY = footY + characterHeight;
    final nowInside = <String>{};
    final entered = <String>[];
    for (var i = 0; i < _triggers.length; i++) {
      final trigger = _triggers[i];
      final hit = trigger.resolveHorizontalPushOut(
        x: x,
        z: z,
        footY: footY,
        headY: headY,
        bodyRadius: bodyRadius,
      );
      if (hit != null) {
        nowInside.add(trigger.id);
        if (_activeTriggers.add(trigger.id)) {
          entered.add(trigger.id);
        }
      }
    }
    final exited = <String>[];
    final previous = _activeTriggers.toList(growable: false);
    for (final id in previous) {
      if (!nowInside.contains(id)) {
        _activeTriggers.remove(id);
        exited.add(id);
      }
    }
    return (
      entered: entered.isEmpty ? const [] : List.unmodifiable(entered),
      exited: exited.isEmpty ? const [] : List.unmodifiable(exited),
    );
  }

  /// Analytical closest-hit raycast against resident solid colliders.
  PhysicsWorldRayHit? raycast(
    Vector3 origin,
    Vector3 direction, {
    double maxDistance = VrPhysicsConstants.defaultMaxRaycastDistance,
    Set<String> ignoredColliderIds = const {},
  }) {
    PhysicsValidator.validateFiniteVector(
      origin,
      VrPhysicsConstants.paramOrigin,
    );
    PhysicsValidator.validateFiniteVector(
      direction,
      VrPhysicsConstants.paramDirection,
    );
    if (direction.length2 <= 0) {
      throw ArgumentError.value(
        direction,
        VrPhysicsConstants.paramDirection,
        VrPhysicsConstants.errNonZeroDirection,
      );
    }
    if (!maxDistance.isFinite || maxDistance <= 0) {
      throw ArgumentError.value(
        maxDistance,
        VrPhysicsConstants.paramMaxDistance,
        VrPhysicsConstants.errPositiveMaxDistance,
      );
    }
    if (_solids.isEmpty) return null;

    final dir = direction.normalized();
    var bestDistance = maxDistance;
    PhysicsWorldRayHit? bestHit;

    for (var i = 0; i < _solids.length; i++) {
      final solid = _solids[i];
      if (ignoredColliderIds.contains(solid.id)) continue;
      final hit = solid.raycastUnit(origin, dir, maxDistance: bestDistance);
      if (hit != null && (bestHit == null || hit.distance < bestDistance)) {
        bestDistance = hit.distance;
        bestHit = PhysicsWorldRayHit(
          collider: solid,
          point: hit.point,
          normal: hit.normal,
          distance: hit.distance,
        );
      }
    }
    return bestHit;
  }

  /// Returns `true` if any solid collider blocks the finite segment `[start, end]`,
  /// excluding a small endpoint margin so targets resting on a surface remain visible.
  bool isSegmentOccluded(
    Vector3 start,
    Vector3 end, {
    double endMarginMeters = 0.02,
    Set<String> ignoredColliderIds = const {},
  }) {
    if (!start.storage.every((v) => v.isFinite) ||
        !end.storage.every((v) => v.isFinite)) {
      return true;
    }
    if (_solids.isEmpty) return false;
    final delta = end - start;
    final length = delta.length;
    if (length <= endMarginMeters) return false;
    final maxT = length - math.min(endMarginMeters, length * 0.1);
    if (maxT <= 1e-5) return false;
    final dir = delta..scale(1.0 / length);

    for (var i = 0; i < _solids.length; i++) {
      final solid = _solids[i];
      if (ignoredColliderIds.contains(solid.id)) continue;
      final hit = solid.raycastUnit(start, dir, maxDistance: maxT);
      if (hit != null && hit.distance > 1e-5 && hit.distance < maxT) {
        return true;
      }
    }
    return false;
  }
}
