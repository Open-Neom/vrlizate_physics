# vrlizate_physics

![Arquitectura de vrlizate_physics](doc/overview.png)

Motor de física local en **Pure Dart** para el **VRlizate SDK** (`v1.0.0`): cuerpos rígidos con gravedad e impulsos, colisiones AABB y esféricas, raycasting 3D, volúmenes de disparo (*triggers*) y locomoción cinemática de personaje con deslizamiento suave en paredes.

> **Cero dependencias de Flutter, GPU, red o Firebase.** Puedes ejecutarlo igual en un visor móvil, en un servidor headless multijugador o en pruebas unitarias de milisegundos.

---

## ¿Qué resuelve y cuándo usarlo?

- **Juegos y salas 3D sin atravesar muros:** define pisos transitables (`PhysicsWalkRegion`) y obstáculos (`PhysicsObstacleBox`), y deja que `PhysicsCharacterSpace.move()` deslice al jugador automáticamente.
- **Láseres, miradas y disparos:** lanza rayos desde el visor o joystick con `PhysicsWorld.raycast()` / `raycastAll()` para saber qué objeto fue apuntado, su normal y distancia exacta.
- **Portales y zonas interactivas:** detecta entradas y salidas limpias con `PhysicsTriggerVolume` (puertas automáticas, áreas de música, teletransporte).
- **Simulación headless determinista:** valida física en servidor o CLI antes de conectar cualquier renderizador.

---

## Instalación

```yaml
dependencies:
  vrlizate_physics: ^1.0.0
  vector_math: ^2.1.4
```

---

## Ejemplos de implementación

El archivo ejecutable [example/vrlizate_physics_example.dart](example/vrlizate_physics_example.dart) incluye los tres escenarios listos para correr con `dart run`.

### 1. Gravedad, cuerpos rígidos y raycasting 3D

```dart
import 'package:vector_math/vector_math.dart';
import 'package:vrlizate_physics/vrlizate_physics.dart';

final crate = PhysicsBody(
  transform: PhysicsPose(position: Vector3(0, 3.0, -4.0)),
  halfExtents: Vector3.all(0.5),
);
final world = PhysicsWorld<PhysicsBody>(groundY: 0.0)..addBody(crate);

// Avanza 1 segundo a 60 Hz
for (var i = 0; i < 60; i++) {
  world.update(1 / 60);
}

// Lanza un rayo desde la altura de los ojos del jugador
final hit = world.raycast(
  Vector3(0, 1.6, 0),
  Vector3(0, -0.35, -1).normalized(),
  maxDistance: 12.0,
);
print('Impacto a ${hit?.distance} m en normal ${hit?.normal}');
```

### 2. Navegación de personaje con *wall-sliding* en salas y pasillos

```dart
final room = PhysicsCharacterSpace(
  regions: [
    PhysicsWalkRegion(-4.0, 4.0, -4.0, 4.0),
    PhysicsWalkRegion(4.0, 8.0, -2.0, 2.0), // Pasillo unido a la sala
  ],
  obstacles: [
    PhysicsObstacleBox(x: 1.0, y: 1.0, z: 0.0, width: 0.3, height: 2.2, depth: 3.0),
  ],
);

var playerPos = Vector3(0.0, 1.6, 0.0);
playerPos = room.move(playerPos, 0.25, 0.15); // Choca en X, desliza suave en Z
```

### 3. Triggers de entrada/salida y colisionadores esféricos

```dart
final portal = PhysicsTriggerVolume(
  id: 'portal-boss-room',
  bounds: PhysicsBounds.fromCenterExtents(Vector3(0, 1, -5), Vector3.all(1.5)),
  onEnter: (body) => print('Entró al portal'),
  onExit: (body) => print('Salió del portal'),
);

final shield = PhysicsSphereCollider(center: Vector3(0, 1.5, -5), radius: 1.2);
final hitDistance = shield.intersectRay(Vector3(0, 1.5, 0), Vector3(0, 0, -1));
```

---

## API principal

| Clase | Rol dentro de la simulación |
| --- | --- |
| `PhysicsWorld<T>` | Bucle de paso fijo (`update(dt)`), suelo plano opcional y `raycast` / `raycastAll`. |
| `PhysicsBody` & `PhysicsPose` | Cuerpo rígido con masa, velocidad, amortiguación y transformada desacoplada del renderer. |
| `PhysicsBounds` & `PhysicsContact` | Caja AABB en metros, pruebas de contención e impulso mínimo de separación. |
| `PhysicsSphereCollider` | Esfera colisionable con `containsPoint`, `intersectsSphere`, `intersectsBounds` e `intersectRay`. |
| `PhysicsTriggerVolume` | Zona no sólida con historial de ocupantes y callbacks `onEnter` / `onExit`. |
| `PhysicsCharacterSpace` | Espacio transitable en XZ (`PhysicsWalkRegion` + `PhysicsObstacleBox`) con *wall-sliding*. |
| `VrPhysicsConstants` | Constantes numéricas y umbrales centralizados del motor. |

---

## Verificación

```sh
dart analyze
dart test
dart run example/vrlizate_physics_example.dart
```

## Licencia

Apache License 2.0 — consulta [LICENSE](LICENSE).
