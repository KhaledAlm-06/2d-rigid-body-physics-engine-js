"use strict";

const assert = require("assert");
const {
  Vec2,
  CircleShape,
  PolygonShape,
  RigidBody,
  PhysicsWorld,
  detectCollision,
  resolveCollision,
  positionalCorrection,
} = require("./main.js");

function testCollisionDetection() {
  // Circle-Circle overlap and separation
  const c1 = new RigidBody(new CircleShape(20), 0, 0, { mass: 1 });
  const c2 = new RigidBody(new CircleShape(15), 30, 0, { mass: 1 });
  const c3 = new RigidBody(new CircleShape(15), 50, 0, { mass: 1 });

  const ccHit = detectCollision(c1, c2);
  assert(ccHit !== null, "Overlapping circles should collide");
  assert(Math.abs(ccHit.penetration - 5) < 1e-6, `Expected penetration 5, got ${ccHit.penetration}`);
  assert(Math.abs(ccHit.normal.x - 1) < 1e-6 && Math.abs(ccHit.normal.y) < 1e-6, "Normal should point from A to B");
  assert.strictEqual(detectCollision(c1, c3), null, "Separated circles should not collide");

  // Polygon-Polygon SAT (rotated overlap vs separated)
  const boxA = new RigidBody(PolygonShape.createBox(40, 40), 100, 100, { angle: 0.4, mass: 1 });
  const boxB = new RigidBody(PolygonShape.createBox(40, 40), 128, 112, { angle: -0.25, mass: 1 });
  const boxC = new RigidBody(PolygonShape.createBox(40, 40), 210, 100, { angle: 0, mass: 1 });

  const ppHit = detectCollision(boxA, boxB);
  assert(ppHit !== null && ppHit.penetration > 0, "Rotated overlapping boxes must be detected by SAT");
  assert(ppHit.contacts.length >= 1, "Polygon manifold should include contact points");
  assert.strictEqual(detectCollision(boxA, boxC), null, "Separated boxes must return null");

  // Circle-Polygon in both argument orders
  const poly = new RigidBody(PolygonShape.createBox(60, 20), 0, 0, { mass: 0 });
  const circle = new RigidBody(new CircleShape(12), 10, -18, { mass: 1 });
  const farCircle = new RigidBody(new CircleShape(12), 10, -40, { mass: 1 });

  const cpHit = detectCollision(circle, poly);
  const pcHit = detectCollision(poly, circle);
  assert(cpHit !== null && Math.abs(cpHit.penetration - 4) < 1e-6, "Circle-polygon overlap should have penetration 4");
  assert(pcHit !== null && Math.abs(pcHit.penetration - 4) < 1e-6, "Polygon-circle order should match penetration");
  assert(cpHit.normal.y > 0.9 && pcHit.normal.y < -0.9, "Normals should oppose when argument order is swapped");
  assert.strictEqual(detectCollision(farCircle, poly), null, "Separated circle and polygon must not collide");

  // Static-Static pair should be ignored
  const s1 = new RigidBody(new CircleShape(20), 0, 0, { mass: 0 });
  const s2 = new RigidBody(new CircleShape(20), 10, 0, { mass: 0 });
  assert.strictEqual(detectCollision(s1, s2), null, "Two static bodies should not generate a collision manifold");
}

function testImpulseResponse() {
  // Head-on elastic collision conserves linear momentum and kinetic energy
  const world = new PhysicsWorld(new Vec2(0, 0), 1);
  const a = world.addBody(new RigidBody(new CircleShape(15), 0, 0, { mass: 2, vx: 80, restitution: 1.0 }));
  const b = world.addBody(new RigidBody(new CircleShape(15), 29, 0, { mass: 6, vx: -20, restitution: 1.0 }));

  const pBefore = a.mass * a.vel.x + b.mass * b.vel.x;
  const keBefore = 0.5 * a.mass * a.vel.lengthSq() + 0.5 * b.mass * b.vel.lengthSq();

  world.step(1 / 60);

  const pAfter = a.mass * a.vel.x + b.mass * b.vel.x;
  const keAfter = 0.5 * a.mass * a.vel.lengthSq() + 0.5 * b.mass * b.vel.lengthSq();

  assert(Math.abs(pAfter - pBefore) < 1e-6, `Momentum not conserved: ${pBefore} vs ${pAfter}`);
  assert(Math.abs(keAfter - keBefore) < 1e-4, `Kinetic energy not conserved: ${keBefore} vs ${keAfter}`);
  assert(a.vel.x < 0 && b.vel.x > 0, "Bodies should rebound in opposite directions");

  // Off-center box impact against static floor with friction produces torque / angular velocity
  const floor = new RigidBody(PolygonShape.createBox(400, 40), 0, 100, {
    mass: 0,
    restitution: 0.2,
    staticFriction: 0.6,
    dynamicFriction: 0.4,
  });
  const fallingBox = new RigidBody(PolygonShape.createBox(40, 40), 0, 62, {
    mass: 2,
    angle: 0.35,
    vx: 50,
    vy: 120,
    restitution: 0.2,
    staticFriction: 0.6,
    dynamicFriction: 0.4,
  });

  const manifold = detectCollision(fallingBox, floor);
  assert(manifold !== null, "Tilted box touching floor should produce manifold");
  resolveCollision(manifold);
  positionalCorrection(manifold);

  assert(fallingBox.vel.y < 120, "Normal impulse should reduce downward velocity");
  assert(fallingBox.vel.x < 50, "Tangential friction impulse should oppose horizontal motion");
  assert(Math.abs(fallingBox.angularVel) > 1e-4, "Off-center contact should induce angular velocity");
}

function testGravityIntegration() {
  const g = 300;
  const dt = 1 / 60;
  const steps = 60; // 1.0 second
  const world = new PhysicsWorld(new Vec2(0, g), 4);

  const dynamicBody = world.addBody(new RigidBody(new CircleShape(10), 100, 0, { mass: 3 }));
  const staticBody = world.addBody(new RigidBody(new CircleShape(10), 200, 50, { mass: 0 }));

  for (let i = 0; i < steps; i++) {
    world.step(dt);
  }

  // Symplectic Euler: v = g * T, y = 0.5 * g * T^2 + 0.5 * g * dt * T
  const T = steps * dt;
  const expectedVy = g * T;
  const expectedY = 0.5 * g * T * (T + dt);

  assert(Math.abs(dynamicBody.vel.x) < 1e-9, "Horizontal velocity should remain zero under vertical gravity");
  assert(Math.abs(dynamicBody.vel.y - expectedVy) < 1e-4, `Expected vy=${expectedVy}, got ${dynamicBody.vel.y}`);
  assert(Math.abs(dynamicBody.pos.y - expectedY) < 1e-3, `Expected y=${expectedY}, got ${dynamicBody.pos.y}`);

  // Static body must ignore gravity
  assert.strictEqual(staticBody.pos.x, 200);
  assert.strictEqual(staticBody.pos.y, 50);
  assert.strictEqual(staticBody.vel.y, 0);

  // External force application should accelerate by F/m and reset after velocity integration
  const thruster = new RigidBody(new CircleShape(5), 0, 0, { mass: 2 });
  thruster.applyForce(new Vec2(20, 0));
  thruster.integrateForces(0.5, new Vec2(0, 0));
  assert(Math.abs(thruster.vel.x - 5) < 1e-9, "Force F=20 on m=2 for dt=0.5 should yield vx=5");
  thruster.integrateVelocity(0.5);
  assert(Math.abs(thruster.pos.x - 2.5) < 1e-9, "Position should advance by vx*dt");
  assert.strictEqual(thruster.force.x, 0, "Force accumulator must reset after step");
}

function testRestitutionBounds() {
  const cases = [
    { eA: 0.0, eB: 0.0, expectedE: 0.0 },
    { eA: 0.5, eB: 0.5, expectedE: 0.5 },
    { eA: 1.0, eB: 1.0, expectedE: 1.0 },
    { eA: 0.25, eB: 0.9, expectedE: 0.25 }, // min(eA, eB)
  ];

  for (const tc of cases) {
    const floor = new RigidBody(PolygonShape.createBox(200, 20), 0, 100, {
      mass: 0,
      restitution: tc.eA,
      staticFriction: 0,
      dynamicFriction: 0,
    });
    const ball = new RigidBody(new CircleShape(10), 0, 81, {
      mass: 1,
      vy: 100,
      restitution: tc.eB,
      staticFriction: 0,
      dynamicFriction: 0,
    });

    const m = detectCollision(ball, floor);
    assert(m !== null, "Ball touching floor must collide");
    resolveCollision(m);

    const expectedVy = -100 * tc.expectedE;
    assert(
      Math.abs(ball.vel.y - expectedVy) < 1e-6,
      `For e=(${tc.eA}, ${tc.eB}), expected vy=${expectedVy}, got ${ball.vel.y}`
    );
    assert(ball.vel.y <= 0 && ball.vel.y >= -100 - 1e-6, "Post-impact velocity must stay within [0, 1] restitution bounds");
  }
}

function main() {
  const tests = [
    ["collision detection (circle, SAT polygon, circle-polygon, static)", testCollisionDetection],
    ["impulse response (momentum, energy, friction, torque)", testImpulseResponse],
    ["gravity integration (symplectic Euler, static immunity, force reset)", testGravityIntegration],
    ["restitution bounds (e=0, 0.5, 1.0, and min(eA, eB))", testRestitutionBounds],
  ];

  for (const [name, fn] of tests) {
    fn();
    console.log(`PASS: ${name}`);
  }
  console.log(`All ${tests.length} test groups passed.`);
}

main();
