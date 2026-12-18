import 'package:vector_math/vector_math.dart';
import 'package:vrlizate_physics/vrlizate_physics.dart';

/// Escenario 1: Simulación de cuerpos rígidos, gravedad y raycasting 3D.
/// Ideal para lanzar proyectiles, detectar impactos de láser o comprobar línea de vista.
void scenarioRigidBodyAndRaycast() {
  final crate = PhysicsBody(
    transform: PhysicsPose(position: Vector3(0, 3.0, -4.0)),
    halfExtents: Vector3.all(0.5),
  );
  final world = PhysicsWorld<PhysicsBody>(groundY: 0.0)..addBody(crate);

  for (var frame = 0; frame < 60; frame++) {
    world.update(1 / 60);
  }

  final hit = world.raycast(
    Vector3(0, 1.6, 0),
    Vector3(0, -0.35, -1).normalized(),
    maxDistance: 12.0,
  );
  assert(crate.transform.position.y >= 0.5);
  assert(hit != null && hit.distance > 0);
  print(
    '[1] Caja tras 1 s en Y=${crate.transform.position.y.toStringAsFixed(2)} m; '
    'raycast impactó a ${hit!.distance.toStringAsFixed(2)} m',
  );
}

/// Escenario 2: Locomoción de personaje con deslizamiento en paredes (wall-sliding).
/// Evita que el jugador atraviese muros o caiga fuera de pisos navegables.
void scenarioCharacterWalkAndWallSlide() {
  final room = PhysicsCharacterSpace(
    regions: [
      PhysicsWalkRegion(-4.0, 4.0, -4.0, 4.0),
      PhysicsWalkRegion(4.0, 8.0, -2.0, 2.0), // Pasillo conectado
    ],
    obstacles: [
      PhysicsObstacleBox(x: 1.0, y: 1.0, z: 0.0, width: 0.3, height: 2.2, depth: 3.0),
    ],
  );

  var playerPos = Vector3(0.0, 1.6, 0.0);
  for (var step = 0; step < 10; step++) {
    // Empuja en diagonal contra la pared: X se detiene y Z desliza suave.
    playerPos = room.move(playerPos, 0.2, 0.15);
  }

  assert(room.canStand(playerPos.x, playerPos.z));
  assert(playerPos.x < 1.0);
  print(
    '[2] Jugador deslizó junto al muro hasta '
    '(${playerPos.x.toStringAsFixed(2)}, ${playerPos.z.toStringAsFixed(2)}) m',
  );
}

/// Escenario 3: Volúmenes de disparo (triggers) y colisionadores esféricos.
/// Útil para portales, zonas de meta, puertas automáticas o campos de fuerza.
void scenarioTriggersAndSphereZones() {
  final events = <String>[];
  final portalZone = PhysicsTriggerVolume(
    id: 'portal-boss-room',
    bounds: PhysicsBounds.fromCenterExtents(Vector3(0, 1, -5), Vector3.all(1.5)),
    onEnter: (_) => events.add('enter'),
    onExit: (_) => events.add('exit'),
  );
  final shield = PhysicsSphereCollider(center: Vector3(0, 1.5, -5), radius: 1.2);

  final player = PhysicsBody(transform: PhysicsPose(position: Vector3(0, 1, -5)));
  portalZone.evaluateBodies([player]);
  final rayToShield = shield.intersectRay(Vector3(0, 1.5, 0), Vector3(0, 0, -1));

  player.transform.position = Vector3(0, 1, 2);
  portalZone.evaluateBodies([player]);

  assert(events.length == 2 && events.first == 'enter' && events.last == 'exit');
  assert(rayToShield != null && (rayToShield - 3.8).abs() < 1e-6);
  print(
    '[3] Trigger registró $events; impacto en escudo esférico a '
    '${rayToShield!.toStringAsFixed(2)} m',
  );
}

void main() {
  scenarioRigidBodyAndRaycast();
  scenarioCharacterWalkAndWallSlide();
  scenarioTriggersAndSphereZones();
}
