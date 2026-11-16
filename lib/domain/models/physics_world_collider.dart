import 'dart:math' as math;

import 'package:vector_math/vector_math.dart';

import '../../utils/constants/vr_physics_constants.dart';
import 'physics_bounds.dart';

/// Supported collision primitive shapes for portable `.vrlw` / SDK world props.
enum PhysicsColliderShape {
  box,
  sphere,
  cylinder,
  capsule;

  static PhysicsColliderShape fromName(String raw) => switch (raw) {
    'box' => PhysicsColliderShape.box,
    'sphere' => PhysicsColliderShape.sphere,
    'cylinder' => PhysicsColliderShape.cylinder,
    'capsule' => PhysicsColliderShape.capsule,
    _ => throw ArgumentError.value(
      raw,
      'shape',
      VrPhysicsConstants.errInvalidWorldCollider,
    ),
  };
}

/// Oriented / positioned meter-scale world collider independent of any renderer.
///
/// Supports `'box'` (with yaw rotation around +Y), `'sphere'`, `'cylinder'`,
/// and `'capsule'`, providing exact horizontal character resolution, vertical
/// support queries, and analytical raycasting.
final class PhysicsWorldCollider {
  PhysicsWorldCollider._({
    required this.id,
    required this.shape,
    required this.center,
    required this.yawRadians,
    required this.halfExtents,
    required this.radius,
    required this.height,
    required this.isTrigger,
    required this.bounds,
  }) : _cosYaw = math.cos(yawRadians),
       _sinYaw = math.sin(yawRadians);

  factory PhysicsWorldCollider({
    required String id,
    required PhysicsColliderShape shape,
    required Vector3 center,
    double yawRadians = 0.0,
    Vector3? halfExtents,
    double? radius,
    double? height,
    bool isTrigger = false,
  }) {
    if (id.trim().isEmpty ||
        !center.x.isFinite ||
        !center.y.isFinite ||
        !center.z.isFinite ||
        !yawRadians.isFinite) {
      throw ArgumentError(VrPhysicsConstants.errInvalidWorldCollider);
    }
    late final Vector3 resolvedHalfExtents;
    late final double resolvedRadius;
    late final double resolvedHeight;
    late final PhysicsBounds resolvedBounds;

    switch (shape) {
      case PhysicsColliderShape.box:
        if (halfExtents == null ||
            !halfExtents.x.isFinite ||
            !halfExtents.y.isFinite ||
            !halfExtents.z.isFinite ||
            halfExtents.x <= 0 ||
            halfExtents.y <= 0 ||
            halfExtents.z <= 0) {
          throw ArgumentError(VrPhysicsConstants.errInvalidWorldCollider);
        }
        resolvedHalfExtents = halfExtents.clone();
        resolvedRadius = math.max(halfExtents.x, halfExtents.z);
        resolvedHeight = halfExtents.y * 2.0;
        final c = math.cos(yawRadians).abs();
        final s = math.sin(yawRadians).abs();
        final worldHx = c * halfExtents.x + s * halfExtents.z;
        final worldHz = s * halfExtents.x + c * halfExtents.z;
        resolvedBounds = PhysicsBounds(
          Vector3(
            center.x - worldHx,
            center.y - halfExtents.y,
            center.z - worldHz,
          ),
          Vector3(
            center.x + worldHx,
            center.y + halfExtents.y,
            center.z + worldHz,
          ),
        );
      case PhysicsColliderShape.sphere:
        if (radius == null || !radius.isFinite || radius <= 0) {
          throw ArgumentError(VrPhysicsConstants.errInvalidWorldCollider);
        }
        resolvedRadius = radius;
        resolvedHeight = radius * 2.0;
        resolvedHalfExtents = Vector3.all(radius);
        resolvedBounds = PhysicsBounds(
          Vector3(center.x - radius, center.y - radius, center.z - radius),
          Vector3(center.x + radius, center.y + radius, center.z + radius),
        );
      case PhysicsColliderShape.cylinder:
      case PhysicsColliderShape.capsule:
        if (radius == null ||
            height == null ||
            !radius.isFinite ||
            !height.isFinite ||
            radius <= 0 ||
            height <= 0) {
          throw ArgumentError(VrPhysicsConstants.errInvalidWorldCollider);
        }
        resolvedRadius = radius;
        resolvedHeight = shape == PhysicsColliderShape.capsule
            ? math.max(height, radius * 2.0)
            : height;
        final halfH = resolvedHeight * 0.5;
        resolvedHalfExtents = Vector3(radius, halfH, radius);
        resolvedBounds = PhysicsBounds(
          Vector3(center.x - radius, center.y - halfH, center.z - radius),
          Vector3(center.x + radius, center.y + halfH, center.z + radius),
        );
    }

    return PhysicsWorldCollider._(
      id: id,
      shape: shape,
      center: center.clone(),
      yawRadians: yawRadians,
      halfExtents: resolvedHalfExtents,
      radius: resolvedRadius,
      height: resolvedHeight,
      isTrigger: isTrigger,
      bounds: resolvedBounds,
    );
  }

  /// Instantiates a world-space collider from an entity placement and local spec.
  factory PhysicsWorldCollider.fromEntity({
    required String id,
    required double entityX,
    required double entityY,
    required double entityZ,
    double yawRadians = 0.0,
    double scale = 1.0,
    required String shapeName,
    List<double>? halfExtents,
    double? radius,
    double? height,
    List<double> offset = const [0, 0, 0],
    bool isTrigger = false,
  }) {
    if (!entityX.isFinite ||
        !entityY.isFinite ||
        !entityZ.isFinite ||
        !yawRadians.isFinite ||
        !scale.isFinite ||
        scale.abs() < 1e-6 ||
        offset.length != 3 ||
        offset.any((v) => !v.isFinite)) {
      throw ArgumentError(VrPhysicsConstants.errInvalidWorldCollider);
    }
    final absScale = scale.abs();
    final c = math.cos(yawRadians);
    final s = math.sin(yawRadians);
    final ox = offset[0] * absScale;
    final oy = offset[1] * absScale;
    final oz = offset[2] * absScale;
    final worldCenter = Vector3(
      entityX + c * ox + s * oz,
      entityY + oy,
      entityZ - s * ox + c * oz,
    );
    final parsedShape = PhysicsColliderShape.fromName(shapeName);
    Vector3? scaledHalfExtents;
    if (parsedShape == PhysicsColliderShape.box) {
      if (halfExtents == null || halfExtents.length != 3) {
        throw ArgumentError(VrPhysicsConstants.errInvalidWorldCollider);
      }
      scaledHalfExtents = Vector3(
        halfExtents[0] * absScale,
        halfExtents[1] * absScale,
        halfExtents[2] * absScale,
      );
    }
    return PhysicsWorldCollider(
      id: id,
      shape: parsedShape,
      center: worldCenter,
      yawRadians: yawRadians,
      halfExtents: scaledHalfExtents,
      radius: radius == null ? null : radius * absScale,
      height: height == null ? null : height * absScale,
      isTrigger: isTrigger,
    );
  }

  final String id;
  final PhysicsColliderShape shape;
  final Vector3 center;
  final double yawRadians;
  final Vector3 halfExtents;
  final double radius;
  final double height;
  final bool isTrigger;
  final PhysicsBounds bounds;
  final double _cosYaw;
  final double _sinYaw;

  double get minY => bounds.min.y;
  double get maxY => bounds.max.y;

  /// Returns `true` if `(x, z)` with horizontal margin [margin] lies over the
  /// collider's horizontal footprint (used for platform support and triggers).
  bool containsHorizontal(double x, double z, {double margin = 0.0}) {
    final dx = x - center.x;
    final dz = z - center.z;
    if (shape == PhysicsColliderShape.box) {
      final localX = _cosYaw * dx - _sinYaw * dz;
      final localZ = _sinYaw * dx + _cosYaw * dz;
      return localX.abs() <= halfExtents.x + margin &&
          localZ.abs() <= halfExtents.z + margin;
    }
    final r = radius + margin;
    return r > 0 && dx * dx + dz * dz <= r * r;
  }

  /// Computes the minimum horizontal push-out vector `(pushX, pushZ)` to
  /// separate a vertical character cylinder `[footY, headY]` of [bodyRadius]
  /// from this collider, or `null` when there is no overlap.
  ({double dx, double dz})? resolveHorizontalPushOut({
    required double x,
    required double z,
    required double footY,
    required double headY,
    required double bodyRadius,
  }) {
    if (headY <= minY || footY >= maxY) return null;

    if (shape == PhysicsColliderShape.box) {
      final relX = x - center.x;
      final relZ = z - center.z;
      // Rotate into box local XZ frame (inverse of rotateY(yaw)).
      final localX = _cosYaw * relX - _sinYaw * relZ;
      final localZ = _sinYaw * relX + _cosYaw * relZ;
      final clampedX = localX.clamp(-halfExtents.x, halfExtents.x);
      final clampedZ = localZ.clamp(-halfExtents.z, halfExtents.z);
      final diffX = localX - clampedX;
      final diffZ = localZ - clampedZ;
      final distSq = diffX * diffX + diffZ * diffZ;
      if (distSq >= bodyRadius * bodyRadius) return null;

      double pushLocalX;
      double pushLocalZ;
      if (distSq > 1e-12) {
        final dist = math.sqrt(distSq);
        final penetration = bodyRadius - dist;
        pushLocalX = (diffX / dist) * penetration;
        pushLocalZ = (diffZ / dist) * penetration;
      } else {
        // Center is inside the box: push out along the shallowest local axis.
        final penX = halfExtents.x + bodyRadius - localX.abs();
        final penZ = halfExtents.z + bodyRadius - localZ.abs();
        if (penX <= penZ) {
          pushLocalX = localX >= 0 ? penX : -penX;
          pushLocalZ = 0.0;
        } else {
          pushLocalX = 0.0;
          pushLocalZ = localZ >= 0 ? penZ : -penZ;
        }
      }
      // Rotate push vector back to world XZ frame.
      return (
        dx: _cosYaw * pushLocalX + _sinYaw * pushLocalZ,
        dz: -_sinYaw * pushLocalX + _cosYaw * pushLocalZ,
      );
    }

    // Effective horizontal radius at [footY, headY] for sphere/capsule/cylinder.
    var effectiveRadius = radius;
    if (shape == PhysicsColliderShape.sphere) {
      final closestY = center.y.clamp(footY, headY);
      final dy = closestY - center.y;
      final rSq = radius * radius - dy * dy;
      if (rSq <= 0) return null;
      effectiveRadius = math.sqrt(rSq);
    } else if (shape == PhysicsColliderShape.capsule) {
      final halfSegment = math.max(0.0, height * 0.5 - radius);
      final segMinY = center.y - halfSegment;
      final segMaxY = center.y + halfSegment;
      final closestSegY = segMinY > headY
          ? segMinY
          : (segMaxY < footY ? segMaxY : center.y);
      final closestCharY = closestSegY.clamp(footY, headY);
      final dy = closestCharY - closestSegY;
      final rSq = radius * radius - dy * dy;
      if (rSq <= 0) return null;
      effectiveRadius = math.sqrt(rSq);
    }

    final dx = x - center.x;
    final dz = z - center.z;
    final combined = effectiveRadius + bodyRadius;
    final distSq = dx * dx + dz * dz;
    if (distSq >= combined * combined) return null;
    if (distSq > 1e-12) {
      final dist = math.sqrt(distSq);
      final pen = combined - dist;
      return (dx: (dx / dist) * pen, dz: (dz / dist) * pen);
    }
    return (dx: combined, dz: 0.0);
  }

  /// Analytical ray intersection against this collider up to [maxDistance].
  ///
  /// [direction] must be unit-length.
  ({double distance, Vector3 point, Vector3 normal})? raycastUnit(
    Vector3 origin,
    Vector3 direction, {
    double maxDistance = VrPhysicsConstants.defaultMaxRaycastDistance,
  }) {
    if (!_intersectsAabb(origin, direction, maxDistance)) return null;

    switch (shape) {
      case PhysicsColliderShape.box:
        return _raycastOrientedBox(origin, direction, maxDistance);
      case PhysicsColliderShape.sphere:
        return _raycastSphere(center, radius, origin, direction, maxDistance);
      case PhysicsColliderShape.cylinder:
        return _raycastCylinder(origin, direction, maxDistance);
      case PhysicsColliderShape.capsule:
        return _raycastCapsule(origin, direction, maxDistance);
    }
  }

  bool _intersectsAabb(Vector3 origin, Vector3 dir, double maxDistance) {
    var tMin = 0.0;
    var tMax = maxDistance;
    for (var axis = 0; axis < 3; axis++) {
      final o = origin[axis];
      final d = dir[axis];
      final minVal = bounds.min[axis];
      final maxVal = bounds.max[axis];
      if (d.abs() < VrPhysicsConstants.rayParallelEpsilon) {
        if (o < minVal || o > maxVal) return false;
      } else {
        final invD = 1.0 / d;
        var t1 = (minVal - o) * invD;
        var t2 = (maxVal - o) * invD;
        if (t1 > t2) {
          final tmp = t1;
          t1 = t2;
          t2 = tmp;
        }
        if (t1 > tMin) tMin = t1;
        if (t2 < tMax) tMax = t2;
        if (tMin > tMax) return false;
      }
    }
    return true;
  }

  ({double distance, Vector3 point, Vector3 normal})? _raycastOrientedBox(
    Vector3 origin,
    Vector3 dir,
    double maxDistance,
  ) {
    final relX = origin.x - center.x;
    final relY = origin.y - center.y;
    final relZ = origin.z - center.z;
    final localO = Vector3(
      _cosYaw * relX - _sinYaw * relZ,
      relY,
      _sinYaw * relX + _cosYaw * relZ,
    );
    final localD = Vector3(
      _cosYaw * dir.x - _sinYaw * dir.z,
      dir.y,
      _sinYaw * dir.x + _cosYaw * dir.z,
    );

    var tMin = 0.0;
    var tMax = maxDistance;
    var hitAxis = -1;
    var hitSign = 0.0;

    for (var axis = 0; axis < 3; axis++) {
      final o = localO[axis];
      final d = localD[axis];
      final h = halfExtents[axis];
      if (d.abs() < VrPhysicsConstants.rayParallelEpsilon) {
        if (o < -h || o > h) return null;
      } else {
        final invD = 1.0 / d;
        var t1 = (-h - o) * invD;
        var t2 = (h - o) * invD;
        var sign = -1.0;
        if (t1 > t2) {
          final tmp = t1;
          t1 = t2;
          t2 = tmp;
          sign = 1.0;
        }
        if (t1 > tMin) {
          tMin = t1;
          hitAxis = axis;
          hitSign = sign;
        }
        if (t2 < tMax) tMax = t2;
        if (tMin > tMax) return null;
      }
    }

    Vector3 worldNormal;
    if (hitAxis == 0) {
      worldNormal = Vector3(_cosYaw * hitSign, 0, -_sinYaw * hitSign);
    } else if (hitAxis == 1) {
      worldNormal = Vector3(0, hitSign, 0);
    } else if (hitAxis == 2) {
      worldNormal = Vector3(_sinYaw * hitSign, 0, _cosYaw * hitSign);
    } else {
      worldNormal = -dir;
    }
    return (
      distance: tMin,
      point: origin + dir * tMin,
      normal: worldNormal,
    );
  }

  static ({double distance, Vector3 point, Vector3 normal})? _raycastSphere(
    Vector3 sphereCenter,
    double r,
    Vector3 origin,
    Vector3 dir,
    double maxDistance,
  ) {
    final ocX = origin.x - sphereCenter.x;
    final ocY = origin.y - sphereCenter.y;
    final ocZ = origin.z - sphereCenter.z;
    final c = ocX * ocX + ocY * ocY + ocZ * ocZ - r * r;
    if (c <= 0) {
      return (distance: 0.0, point: origin.clone(), normal: -dir);
    }
    final b = ocX * dir.x + ocY * dir.y + ocZ * dir.z;
    if (b >= 0) return null;
    final disc = b * b - c;
    if (disc < 0) return null;
    final t = -b - math.sqrt(disc);
    if (t < 0 || t > maxDistance) return null;
    final point = origin + dir * t;
    final normal = (point - sphereCenter)..normalize();
    return (distance: t, point: point, normal: normal);
  }

  ({double distance, Vector3 point, Vector3 normal})? _raycastCylinder(
    Vector3 origin,
    Vector3 dir,
    double maxDistance,
  ) {
    final halfH = height * 0.5;
    final minCapY = center.y - halfH;
    final maxCapY = center.y + halfH;
    final ox = origin.x - center.x;
    final oz = origin.z - center.z;
    final insideSide = ox * ox + oz * oz <= radius * radius;
    if (insideSide && origin.y >= minCapY && origin.y <= maxCapY) {
      return (distance: 0.0, point: origin.clone(), normal: -dir);
    }

    double bestT = double.infinity;
    Vector3? bestNormal;

    final a = dir.x * dir.x + dir.z * dir.z;
    if (a > VrPhysicsConstants.rayParallelEpsilon) {
      final b = ox * dir.x + oz * dir.z;
      final c = ox * ox + oz * oz - radius * radius;
      final disc = b * b - a * c;
      if (disc >= 0) {
        final sqrtDisc = math.sqrt(disc);
        for (final sign in const [-1.0, 1.0]) {
          final t = (-b + sign * sqrtDisc) / a;
          if (t >= 0 && t <= maxDistance && t < bestT) {
            final y = origin.y + dir.y * t;
            if (y >= minCapY && y <= maxCapY) {
              bestT = t;
              final nx = (ox + dir.x * t) / radius;
              final nz = (oz + dir.z * t) / radius;
              bestNormal = Vector3(nx, 0, nz)..normalize();
            }
          }
        }
      }
    }

    if (dir.y.abs() > VrPhysicsConstants.rayParallelEpsilon) {
      for (final cap in [(minCapY, -1.0), (maxCapY, 1.0)]) {
        final t = (cap.$1 - origin.y) / dir.y;
        if (t >= 0 && t <= maxDistance && t < bestT) {
          final hx = ox + dir.x * t;
          final hz = oz + dir.z * t;
          if (hx * hx + hz * hz <= radius * radius) {
            bestT = t;
            bestNormal = Vector3(0, cap.$2, 0);
          }
        }
      }
    }

    if (bestNormal == null) return null;
    return (
      distance: bestT,
      point: origin + dir * bestT,
      normal: bestNormal,
    );
  }

  ({double distance, Vector3 point, Vector3 normal})? _raycastCapsule(
    Vector3 origin,
    Vector3 dir,
    double maxDistance,
  ) {
    final halfSegment = math.max(0.0, height * 0.5 - radius);
    if (halfSegment <= 1e-6) {
      return _raycastSphere(center, radius, origin, dir, maxDistance);
    }
    final bottomSphere = Vector3(center.x, center.y - halfSegment, center.z);
    final topSphere = Vector3(center.x, center.y + halfSegment, center.z);

    // Check if origin starts inside the capsule.
    final clampedY = origin.y.clamp(bottomSphere.y, topSphere.y);
    final dx0 = origin.x - center.x;
    final dy0 = origin.y - clampedY;
    final dz0 = origin.z - center.z;
    if (dx0 * dx0 + dy0 * dy0 + dz0 * dz0 <= radius * radius) {
      return (distance: 0.0, point: origin.clone(), normal: -dir);
    }

    double bestT = double.infinity;
    Vector3? bestNormal;

    // Infinite cylinder body clipped to [bottomSphere.y, topSphere.y].
    final ox = origin.x - center.x;
    final oz = origin.z - center.z;
    final a = dir.x * dir.x + dir.z * dir.z;
    if (a > VrPhysicsConstants.rayParallelEpsilon) {
      final b = ox * dir.x + oz * dir.z;
      final c = ox * ox + oz * oz - radius * radius;
      final disc = b * b - a * c;
      if (disc >= 0) {
        final t = (-b - math.sqrt(disc)) / a;
        if (t >= 0 && t <= maxDistance) {
          final y = origin.y + dir.y * t;
          if (y >= bottomSphere.y && y <= topSphere.y) {
            bestT = t;
            bestNormal = Vector3(ox + dir.x * t, 0, oz + dir.z * t)
              ..normalize();
          }
        }
      }
    }

    for (final capCenter in [bottomSphere, topSphere]) {
      final hit = _raycastSphere(capCenter, radius, origin, dir, maxDistance);
      if (hit != null && hit.distance < bestT) {
        bestT = hit.distance;
        bestNormal = hit.normal;
      }
    }

    if (bestNormal == null) return null;
    return (
      distance: bestT,
      point: origin + dir * bestT,
      normal: bestNormal,
    );
  }
}
