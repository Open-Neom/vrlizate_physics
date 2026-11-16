import 'dart:math' as math;

import 'package:vector_math/vector_math.dart';

import '../../utils/constants/vr_physics_constants.dart';
import '../../utils/physics_validator.dart';
import 'physics_body.dart';

/// Represents a detected AABB contact between two [PhysicsBody] instances.
final class PhysicsContact {
  static final Vector3 _scratchMinA = Vector3.zero();
  static final Vector3 _scratchMaxA = Vector3.zero();
  static final Vector3 _scratchMinB = Vector3.zero();
  static final Vector3 _scratchMaxB = Vector3.zero();

  final PhysicsBody bodyA;
  final PhysicsBody bodyB;
  final Vector3 normal;
  final double penetrationDepth;

  PhysicsContact({
    required this.bodyA,
    required this.bodyB,
    required Vector3 normal,
    required this.penetrationDepth,
  }) : normal = normal.clone();

  PhysicsContact._owned({
    required this.bodyA,
    required this.bodyB,
    required this.normal,
    required this.penetrationDepth,
  });

  /// Detects a minimum-axis AABB contact between [a] and [b], or returns `null`.
  static PhysicsContact? detect(PhysicsBody a, PhysicsBody b) {
    if (identical(a, b) || (a.isStatic && b.isStatic)) return null;
    a.validateState();
    b.validateState();

    // Extract A's and B's Float32-rounded bounds into stack scalars:
    // 1) Fast path applies only to concrete PhysicsBody instances without
    //    boundsProvider so PhysicsBody subclasses overriding `get bounds`
    //    preserve 100% polymorphism (SAIA-ENGINE-010).
    // 2) Both A and B are always evaluated before returning null so observable
    //    provider/getter side effects and exceptions match original `a.bounds`
    //    then `b.bounds` evaluation order even when A's bounds is null.
    // 3) A's components are copied to scalars before evaluating B so re-entrant
    //    nested PhysicsContact.detect calls inside B cannot corrupt A (SAIA-ENGINE-009).
    double minAx = 0, minAy = 0, minAz = 0, maxAx = 0, maxAy = 0, maxAz = 0;
    final bool hasA;
    if (a.runtimeType == PhysicsBody && a.boundsProvider == null) {
      final posA = a.transform.position;
      final extA = a.halfExtents;
      _scratchMinA.setValues(posA.x - extA.x, posA.y - extA.y, posA.z - extA.z);
      _scratchMaxA.setValues(posA.x + extA.x, posA.y + extA.y, posA.z + extA.z);
      PhysicsValidator.validateFiniteVector(
        _scratchMinA,
        VrPhysicsConstants.paramMin,
      );
      PhysicsValidator.validateFiniteVector(
        _scratchMaxA,
        VrPhysicsConstants.paramMax,
      );
      minAx = _scratchMinA.x;
      minAy = _scratchMinA.y;
      minAz = _scratchMinA.z;
      maxAx = _scratchMaxA.x;
      maxAy = _scratchMaxA.y;
      maxAz = _scratchMaxA.z;
      hasA = true;
    } else {
      final boundsA = a.bounds;
      if (boundsA == null) {
        hasA = false;
      } else {
        final minA = boundsA.min;
        final maxA = boundsA.max;
        minAx = minA.x;
        minAy = minA.y;
        minAz = minA.z;
        maxAx = maxA.x;
        maxAy = maxA.y;
        maxAz = maxA.z;
        hasA = true;
      }
    }

    double minBx = 0, minBy = 0, minBz = 0, maxBx = 0, maxBy = 0, maxBz = 0;
    final bool hasB;
    if (b.runtimeType == PhysicsBody && b.boundsProvider == null) {
      final posB = b.transform.position;
      final extB = b.halfExtents;
      _scratchMinB.setValues(posB.x - extB.x, posB.y - extB.y, posB.z - extB.z);
      _scratchMaxB.setValues(posB.x + extB.x, posB.y + extB.y, posB.z + extB.z);
      PhysicsValidator.validateFiniteVector(
        _scratchMinB,
        VrPhysicsConstants.paramMin,
      );
      PhysicsValidator.validateFiniteVector(
        _scratchMaxB,
        VrPhysicsConstants.paramMax,
      );
      minBx = _scratchMinB.x;
      minBy = _scratchMinB.y;
      minBz = _scratchMinB.z;
      maxBx = _scratchMaxB.x;
      maxBy = _scratchMaxB.y;
      maxBz = _scratchMaxB.z;
      hasB = true;
    } else {
      final boundsB = b.bounds;
      if (boundsB == null) {
        hasB = false;
      } else {
        final minB = boundsB.min;
        final maxB = boundsB.max;
        minBx = minB.x;
        minBy = minB.y;
        minBz = minB.z;
        maxBx = maxB.x;
        maxBy = maxB.y;
        maxBz = maxB.z;
        hasB = true;
      }
    }

    if (!hasA || !hasB) return null;

    final posX = maxAx - minBx;
    final negX = maxBx - minAx;
    if (posX <= 0 || negX <= 0) return null;
    var overlap = math.min(posX, negX);
    var axis = 0;
    var direction = posX <= negX ? 1.0 : -1.0;

    final posY = maxAy - minBy;
    final negY = maxBy - minAy;
    if (posY <= 0 || negY <= 0) return null;
    final penY = math.min(posY, negY);
    if (penY < overlap) {
      overlap = penY;
      axis = 1;
      direction = posY <= negY ? 1.0 : -1.0;
    }

    final posZ = maxAz - minBz;
    final negZ = maxBz - minAz;
    if (posZ <= 0 || negZ <= 0) return null;
    final penZ = math.min(posZ, negZ);
    if (penZ < overlap) {
      overlap = penZ;
      axis = 2;
      direction = posZ <= negZ ? 1.0 : -1.0;
    }

    final normal = Vector3.zero()..[axis] = direction;
    return PhysicsContact._owned(
      bodyA: a,
      bodyB: b,
      normal: normal,
      penetrationDepth: overlap,
    );
  }

  /// Resolves linear velocity impulse and positional overlap between [bodyA] and [bodyB].
  void resolve() {
    final inverseA = bodyA.inverseMass;
    final inverseB = bodyB.inverseMass;
    final inverseTotal = inverseA + inverseB;
    if (inverseTotal <= 0) return;

    final relativeSpeed = (bodyB.velocity - bodyA.velocity).dot(normal);
    if (relativeSpeed < 0) {
      final restitution =
          (bodyA.restitution + bodyB.restitution) /
          VrPhysicsConstants.restitutionAverageDivisor;
      final impulse = -(1 + restitution) * relativeSpeed / inverseTotal;
      bodyA.applyImpulse(normal * -impulse);
      bodyB.applyImpulse(normal * impulse);
    }
    if (!bodyA.isStatic) {
      bodyA.transform.position -=
          normal * (penetrationDepth * inverseA / inverseTotal);
      bodyA.transform.onChanged();
      bodyA.isSleeping = false;
    }
    if (!bodyB.isStatic) {
      bodyB.transform.position +=
          normal * (penetrationDepth * inverseB / inverseTotal);
      bodyB.transform.onChanged();
      bodyB.isSleeping = false;
    }
  }
}
