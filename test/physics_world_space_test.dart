import 'dart:math' as math;

import 'package:test/test.dart';
import 'package:vector_math/vector_math.dart';
import 'package:vrlizate_physics/vrlizate_physics.dart';

void main() {
  group('PhysicsWorldCollider & PhysicsWorldSpace', () {
    test('blocks and slides smoothly along yaw-rotated box, sphere, cylinder and capsule', () {
      final space = PhysicsWorldSpace();
      space.replaceColliders([
        PhysicsWorldCollider.fromEntity(
          id: 'wall.angled',
          entityX: 0,
          entityY: 0,
          entityZ: -2.0,
          yawRadians: math.pi / 4,
          shapeName: 'box',
          halfExtents: const [2.0, 1.5, 0.2],
          offset: const [0, 1.5, 0],
        ),
        PhysicsWorldCollider.fromEntity(
          id: 'pillar.cyl',
          entityX: 3.0,
          entityY: 0,
          entityZ: 0,
          shapeName: 'cylinder',
          radius: 0.5,
          height: 2.4,
          offset: const [0, 1.2, 0],
        ),
        PhysicsWorldCollider.fromEntity(
          id: 'totem.cap',
          entityX: -3.0,
          entityY: 0,
          entityZ: 0,
          shapeName: 'capsule',
          radius: 0.4,
          height: 2.2,
          offset: const [0, 1.1, 0],
        ),
      ]);

      // Walk straight toward the 45-degree wall: should block Z penetration and slide along X.
      var eye = Vector3(0, 1.6, 0);
      for (var i = 0; i < 12; i++) {
        final step = space.stepEyePosition(
          previousEye: eye,
          desiredEye: eye + Vector3(0, 0, -0.35),
          dt: 1 / 60,
        );
        eye = step.eyePosition;
      }
      expect(eye.x.abs(), greaterThan(0.25));
      expect(eye.y, closeTo(1.6, 1e-5));

      // Walk into cylinder pillar: stops at radius + bodyRadius = 0.75 m.
      var cylEye = Vector3(1.5, 1.6, 0);
      for (var i = 0; i < 8; i++) {
        cylEye = space
            .stepEyePosition(
              previousEye: cylEye,
              desiredEye: cylEye + Vector3(0.4, 0, 0),
              dt: 1 / 60,
            )
            .eyePosition;
      }
      expect((cylEye.x - 3.0).abs(), greaterThanOrEqualTo(0.749));
    });

    test('steps up onto low platforms, jumps, and falls smoothly under gravity', () {
      final space = PhysicsWorldSpace();
      space.replaceColliders([
        PhysicsWorldCollider.fromEntity(
          id: 'step.plaza',
          entityX: 0,
          entityY: 0,
          entityZ: -1.5,
          shapeName: 'box',
          halfExtents: const [1.5, 0.175, 1.0],
          offset: const [0, 0.175, 0], // topY = 0.35 <= maxStepHeight (0.42)
        ),
      ]);

      var eye = Vector3(0, 1.6, 0);
      for (var i = 0; i < 6; i++) {
        eye = space
            .stepEyePosition(
              previousEye: eye,
              desiredEye: eye + Vector3(0, 0, -0.3),
              dt: 1 / 60,
            )
            .eyePosition;
      }
      // Stepped onto the 0.35 m platform -> eye at 1.95 m.
      expect(eye.y, closeTo(1.95, 1e-4));
      expect(space.isGrounded, isTrue);

      // Jump from the platform.
      final jumped = space.stepEyePosition(
        previousEye: eye,
        desiredEye: eye,
        dt: 1 / 60,
        jumpRequested: true,
      );
      expect(jumped.eyePosition.y, greaterThan(1.95));
      expect(jumped.grounded, isFalse);

      // Walk off the platform and let gravity bring eye back to 1.6 m.
      eye = Vector3(0, 1.95, 0.2);
      space.resetCharacterState(grounded: false);
      for (var i = 0; i < 45; i++) {
        eye = space
            .stepEyePosition(
              previousEye: eye,
              desiredEye: eye,
              dt: 1 / 60,
            )
            .eyePosition;
      }
      expect(eye.y, closeTo(1.6, 1e-4));
      expect(space.isGrounded, isTrue);
    });

    test('evaluates trigger enter and exit transitions', () {
      final space = PhysicsWorldSpace();
      space.replaceColliders([
        PhysicsWorldCollider.fromEntity(
          id: 'portal.zone',
          entityX: 0,
          entityY: 0,
          entityZ: -1.0,
          shapeName: 'sphere',
          radius: 0.8,
          offset: const [0, 1.0, 0],
          isTrigger: true,
        ),
      ]);

      final enter = space.stepEyePosition(
        previousEye: Vector3(0, 1.6, 0.5),
        desiredEye: Vector3(0, 1.6, -0.4),
        dt: 1 / 60,
      );
      expect(enter.enteredTriggers, ['portal.zone']);
      expect(enter.exitedTriggers, isEmpty);

      var current = enter.eyePosition;
      while (current.z > -1.9) {
        final step = space.stepEyePosition(
          previousEye: current,
          desiredEye: Vector3(0, 1.6, current.z - 0.4),
          dt: 1 / 60,
        );
        expect(step.enteredTriggers, isEmpty);
        expect(step.exitedTriggers, isEmpty);
        current = step.eyePosition;
      }

      final leave = space.stepEyePosition(
        previousEye: current,
        desiredEye: Vector3(0, 1.6, current.z - 0.4),
        dt: 1 / 60,
      );
      expect(leave.enteredTriggers, isEmpty);
      expect(leave.exitedTriggers, ['portal.zone']);
    });

    test('analytical raycast and segment occlusion resolve all four shapes', () {
      final space = PhysicsWorldSpace();
      space.replaceColliders([
        PhysicsWorldCollider.fromEntity(
          id: 'box.1',
          entityX: 0,
          entityY: 1,
          entityZ: -5,
          shapeName: 'box',
          halfExtents: const [1, 1, 0.5],
        ),
        PhysicsWorldCollider.fromEntity(
          id: 'sphere.1',
          entityX: 0,
          entityY: 1,
          entityZ: -3,
          shapeName: 'sphere',
          radius: 0.5,
        ),
        PhysicsWorldCollider.fromEntity(
          id: 'capsule.1',
          entityX: 2,
          entityY: 1,
          entityZ: -4,
          shapeName: 'capsule',
          radius: 0.4,
          height: 1.8,
        ),
        PhysicsWorldCollider.fromEntity(
          id: 'cylinder.1',
          entityX: -2,
          entityY: 1,
          entityZ: -4,
          shapeName: 'cylinder',
          radius: 0.4,
          height: 1.6,
        ),
      ]);

      final hit = space.raycast(Vector3(0, 1, 0), Vector3(0, 0, -1));
      expect(hit, isNotNull);
      expect(hit!.collider.id, 'sphere.1');
      expect(hit.distance, closeTo(2.5, 1e-5));
      expect(hit.normal.z, closeTo(1.0, 1e-5));

      final hitIgnoringSphere = space.raycast(
        Vector3(0, 1, 0),
        Vector3(0, 0, -1),
        ignoredColliderIds: const {'sphere.1'},
      );
      expect(hitIgnoringSphere!.collider.id, 'box.1');
      expect(hitIgnoringSphere.distance, closeTo(4.5, 1e-5));

      expect(
        space.isSegmentOccluded(Vector3(0, 1, 0), Vector3(0, 1, -6)),
        isTrue,
      );
      expect(
        space.isSegmentOccluded(Vector3(0, 3.5, 0), Vector3(0, 3.5, -6)),
        isFalse,
      );
      expect(
        space.raycast(Vector3(2, 1, 0), Vector3(0, 0, -1))!.collider.id,
        'capsule.1',
      );
      expect(
        space.raycast(Vector3(-2, 1, 0), Vector3(0, 0, -1))!.collider.id,
        'cylinder.1',
      );
    });
  });
}
