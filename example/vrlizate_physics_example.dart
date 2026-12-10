import 'package:vector_math/vector_math.dart';
import 'package:vrlizate_physics/vrlizate_physics.dart';

/// Minimal example constructing a bounded AABB collision box.
PhysicsBounds buildRoomBounds() {
  return PhysicsBounds.fromCenterExtents(
    Vector3(0, 1.5, 0),
    Vector3(4.0, 1.5, 4.0),
  );
}

void main() {
  final bounds = buildRoomBounds();
  assert(bounds.containsPoint(Vector3(0, 1.0, 0)));
}
