import 'package:vector_math/vector_math.dart';
import 'package:vrlizate_core/vrlizate_core.dart';

import 'physics_body.dart';

/// Represents a raycast intersection with a [PhysicsBody].
final class PhysicsRaycastHit implements VrSpatialRayHit {
  final PhysicsBody body;
  @override
  final Vector3 point;
  @override
  final Vector3 normal;
  @override
  final double distance;

  @override
  String get targetId => 'physics_body_${identityHashCode(body)}';

  PhysicsRaycastHit({
    required this.body,
    required Vector3 point,
    required Vector3 normal,
    required this.distance,
  }) : point = point.clone(),
       normal = normal.clone();
}
