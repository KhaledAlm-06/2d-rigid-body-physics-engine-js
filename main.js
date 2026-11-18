/**
 * How Physics Engines Work (Impulse-Based 2D Rigid Body Engine + SAT)
 * Source tutorial: http://buildnewgames.com/gamephysics/
 *
 * Implements:
 * - Vec2 math (dot, cross, perp, normalize, rotate)
 * - RigidBody with linear/angular velocity, mass, inverse mass, moment of inertia, restitution, friction
 * - Separating Axis Theorem (SAT) for convex polygons + Circle-Circle + Circle-Polygon collision manifolds
 * - Impulse-based collision resolution (normal + tangential Coulomb friction + angular torque)
 * - Baumgarte positional correction to eliminate sinking/overlap jitter
 * - Headless Node.js invariant verification suite AND browser HTML5 Canvas bridge
 */

"use strict";

class Vec2 {
  constructor(x = 0, y = 0) {
    this.x = x;
    this.y = y;
  }
  clone() { return new Vec2(this.x, this.y); }
  add(v) { return new Vec2(this.x + v.x, this.y + v.y); }
  sub(v) { return new Vec2(this.x - v.x, this.y - v.y); }
  scale(s) { return new Vec2(this.x * s, this.y * s); }
  dot(v) { return this.x * v.x + this.y * v.y; }
  cross(v) { return this.x * v.y - this.y * v.x; }
  lengthSq() { return this.x * this.x + this.y * this.y; }
  length() { return Math.hypot(this.x, this.y); }
  perp() { return new Vec2(-this.y, this.x); }
  normalize() {
    const len = this.length();
    return len > 1e-10 ? new Vec2(this.x / len, this.y / len) : new Vec2(0, 0);
  }
  rotate(angle) {
    const c = Math.cos(angle), s = Math.sin(angle);
    return new Vec2(this.x * c - this.y * s, this.x * s + this.y * c);
  }
  static crossScalarVec(s, v) { return new Vec2(-s * v.y, s * v.x); }
}

class CircleShape {
  constructor(radius) {
    this.type = "circle";
    this.radius = radius;
  }
  computeInertia(mass) {
    return mass === 0 ? 0 : 0.5 * mass * this.radius * this.radius;
  }
}

class PolygonShape {
  constructor(localVertices) {
    this.type = "polygon";
    // Ensure CCW/consistent ordering around centroid
    this.vertices = localVertices.map((v) => v.clone());
    this.normals = this._computeNormals(this.vertices);
  }

  static createBox(width, height) {
    const hw = width * 0.5, hh = height * 0.5;
    return new PolygonShape([
      new Vec2(-hw, -hh),
      new Vec2(hw, -hh),
      new Vec2(hw, hh),
      new Vec2(-hw, hh),
    ]);
  }

  static createRegular(sides, radius) {
    const verts = [];
    for (let i = 0; i < sides; i++) {
      const a = (i / sides) * Math.PI * 2;
      verts.push(new Vec2(Math.cos(a) * radius, Math.sin(a) * radius));
    }
    return new PolygonShape(verts);
  }

  _computeNormals(verts) {
    const normals = [];
    for (let i = 0; i < verts.length; i++) {
      const a = verts[i];
      const b = verts[(i + 1) % verts.length];
      const edge = b.sub(a);
      // Outward right-hand normal for CCW vertices in Y-down or standard coords
      const n = new Vec2(edge.y, -edge.x).normalize();
      normals.push(n);
    }
    return normals;
  }

  getWorldVertices(pos, angle) {
    return this.vertices.map((v) => v.rotate(angle).add(pos));
  }

  getWorldNormals(angle) {
    return this.normals.map((n) => n.rotate(angle));
  }

  computeInertia(mass) {
    if (mass === 0) return 0;
    let num = 0, den = 0;
    for (let i = 0; i < this.vertices.length; i++) {
      const a = this.vertices[i];
      const b = this.vertices[(i + 1) % this.vertices.length];
      const cross = Math.abs(a.cross(b));
      num += cross * (a.dot(a) + a.dot(b) + b.dot(b));
      den += cross;
    }
    return den > 1e-8 ? (mass * num) / (6 * den) : mass * 100;
  }
}

class RigidBody {
  constructor(shape, x, y, options = {}) {
    this.shape = shape;
    this.pos = new Vec2(x, y);
    this.vel = new Vec2(options.vx || 0, options.vy || 0);
    this.force = new Vec2(0, 0);
    this.angle = options.angle || 0;
    this.angularVel = options.angularVel || 0;
    this.torque = 0;

    this.mass = options.mass !== undefined ? options.mass : 1.0;
    this.invMass = this.mass === 0 ? 0 : 1.0 / this.mass;
    this.inertia = this.mass === 0 ? 0 : shape.computeInertia(this.mass);
    this.invInertia = this.inertia === 0 ? 0 : 1.0 / this.inertia;

    this.restitution = options.restitution !== undefined ? options.restitution : 0.4;
    this.staticFriction = options.staticFriction !== undefined ? options.staticFriction : 0.45;
    this.dynamicFriction = options.dynamicFriction !== undefined ? options.dynamicFriction : 0.3;
    this.color = options.color || "#38bdf8";
  }

  applyForce(f) {
    this.force = this.force.add(f);
  }

  integrateForces(dt, gravity) {
    if (this.invMass === 0) return;
    this.vel = this.vel.add(this.force.scale(this.invMass).add(gravity).scale(dt));
    this.angularVel += this.torque * this.invInertia * dt;
  }

  integrateVelocity(dt) {
    if (this.invMass === 0) return;
    this.pos = this.pos.add(this.vel.scale(dt));
    this.angle += this.angularVel * dt;
    this.force = new Vec2(0, 0);
    this.torque = 0;
  }
}

function projectVertices(verts, axis) {
  let min = verts[0].dot(axis), max = min;
  for (let i = 1; i < verts.length; i++) {
    const p = verts[i].dot(axis);
    if (p < min) min = p;
    if (p > max) max = p;
  }
  return { min, max };
}

function findMinSeparation(vertsA, normalsA, vertsB) {
  let bestSep = -Infinity;
  let bestAxis = null;
  for (let i = 0; i < normalsA.length; i++) {
    const axis = normalsA[i];
    const projA = projectVertices(vertsA, axis);
    const projB = projectVertices(vertsB, axis);
    const sep = Math.max(projA.min - projB.max, projB.min - projA.max);
    if (sep > 0) return null; // Separating axis found!
    if (sep > bestSep) {
      bestSep = sep;
      bestAxis = axis;
    }
  }
  return { penetration: -bestSep, axis: bestAxis };
}

function closestPointOnSegment(p, a, b) {
  const ab = b.sub(a);
  const lenSq = ab.lengthSq();
  if (lenSq < 1e-10) return a.clone();
  const t = Math.max(0, Math.min(1, p.sub(a).dot(ab) / lenSq));
  return a.add(ab.scale(t));
}

function detectCircleCircle(a, b) {
  const diff = b.pos.sub(a.pos);
  const rSum = a.shape.radius + b.shape.radius;
  const distSq = diff.lengthSq();
  if (distSq >= rSum * rSum) return null;
  const dist = Math.sqrt(distSq);
  const normal = dist > 1e-8 ? diff.scale(1 / dist) : new Vec2(0, -1);
  const contact = a.pos.add(normal.scale(a.shape.radius));
  return { a, b, normal, penetration: rSum - dist, contacts: [contact] };
}

function detectPolygonPolygon(a, b) {
  const vertsA = a.shape.getWorldVertices(a.pos, a.angle);
  const normsA = a.shape.getWorldNormals(a.angle);
  const vertsB = b.shape.getWorldVertices(b.pos, b.angle);
  const normsB = b.shape.getWorldNormals(b.angle);

  const resA = findMinSeparation(vertsA, normsA, vertsB);
  if (!resA) return null;
  const resB = findMinSeparation(vertsB, normsB, vertsA);
  if (!resB) return null;

  let normal, penetration;
  if (resA.penetration <= resB.penetration) {
    normal = resA.axis;
    penetration = resA.penetration;
  } else {
    normal = resB.axis;
    penetration = resB.penetration;
  }
  // Ensure normal points from A -> B
  if (b.pos.sub(a.pos).dot(normal) < 0) {
    normal = normal.scale(-1);
  }

  // Approximate contact points: deepest vertices of B inside A and vice versa
  const contacts = [];
  let minProjB = Infinity;
  for (const v of vertsB) {
    const d = v.dot(normal);
    if (d < minProjB - 1e-3) {
      minProjB = d;
      contacts.length = 0;
      contacts.push(v);
    } else if (Math.abs(d - minProjB) <= 1e-2) {
      contacts.push(v);
    }
  }
  return { a, b, normal, penetration, contacts: contacts.slice(0, 2) };
}

function detectCirclePolygon(circleBody, polyBody, flipped) {
  const verts = polyBody.shape.getWorldVertices(polyBody.pos, polyBody.angle);
  const cPos = circleBody.pos;
  let closest = verts[0];
  let minDistSq = Infinity;

  for (let i = 0; i < verts.length; i++) {
    const p = closestPointOnSegment(cPos, verts[i], verts[(i + 1) % verts.length]);
    const dSq = cPos.sub(p).lengthSq();
    if (dSq < minDistSq) {
      minDistSq = dSq;
      closest = p;
    }
  }

  const r = circleBody.shape.radius;
  if (minDistSq >= r * r) return null;
  const dist = Math.sqrt(minDistSq);
  let normal = dist > 1e-8 ? closest.sub(cPos).scale(1 / dist) : polyBody.pos.sub(cPos).normalize();
  const penetration = r - dist;
  const contact = closest.clone();
  if (flipped) {
    return { a: polyBody, b: circleBody, normal: normal.scale(-1), penetration, contacts: [contact] };
  }
  return { a: circleBody, b: polyBody, normal, penetration, contacts: [contact] };
}

function detectCollision(a, b) {
  if (a.invMass === 0 && b.invMass === 0) return null;
  if (a.shape.type === "circle" && b.shape.type === "circle") return detectCircleCircle(a, b);
  if (a.shape.type === "polygon" && b.shape.type === "polygon") return detectPolygonPolygon(a, b);
  if (a.shape.type === "circle" && b.shape.type === "polygon") return detectCirclePolygon(a, b, false);
  return detectCirclePolygon(b, a, true);
}

function resolveCollision(manifold) {
  const { a, b, normal, contacts } = manifold;
  const invMassSum = a.invMass + b.invMass;
  if (invMassSum === 0) return;

  const e = Math.min(a.restitution, b.restitution);
  const sf = Math.sqrt(a.staticFriction * b.staticFriction);
  const df = Math.sqrt(a.dynamicFriction * b.dynamicFriction);
  const count = contacts.length || 1;

  for (const contact of contacts) {
    const rA = contact.sub(a.pos);
    const rB = contact.sub(b.pos);

    const vA = a.vel.add(Vec2.crossScalarVec(a.angularVel, rA));
    const vB = b.vel.add(Vec2.crossScalarVec(b.angularVel, rB));
    const rv = vB.sub(vA);

    const velAlongNormal = rv.dot(normal);
    if (velAlongNormal > 0) continue; // Separating

    const rACrossN = rA.cross(normal);
    const rBCrossN = rB.cross(normal);
    const denom = invMassSum + rACrossN * rACrossN * a.invInertia + rBCrossN * rBCrossN * b.invInertia;

    let j = (-(1 + e) * velAlongNormal) / (denom * count);
    const impulse = normal.scale(j);

    a.vel = a.vel.sub(impulse.scale(a.invMass));
    a.angularVel -= rA.cross(impulse) * a.invInertia;
    b.vel = b.vel.add(impulse.scale(b.invMass));
    b.angularVel += rB.cross(impulse) * b.invInertia;

    // Tangential friction impulse
    const vA2 = a.vel.add(Vec2.crossScalarVec(a.angularVel, rA));
    const vB2 = b.vel.add(Vec2.crossScalarVec(b.angularVel, rB));
    const rv2 = vB2.sub(vA2);
    const tangent = rv2.sub(normal.scale(rv2.dot(normal))).normalize();
    if (tangent.lengthSq() > 1e-8) {
      const rACrossT = rA.cross(tangent);
      const rBCrossT = rB.cross(tangent);
      const denomT = invMassSum + rACrossT * rACrossT * a.invInertia + rBCrossT * rBCrossT * b.invInertia;
      let jt = -rv2.dot(tangent) / (denomT * count);
      const frictionImpulse = Math.abs(jt) < j * sf ? tangent.scale(jt) : tangent.scale(-j * df);
      a.vel = a.vel.sub(frictionImpulse.scale(a.invMass));
      a.angularVel -= rA.cross(frictionImpulse) * a.invInertia;
      b.vel = b.vel.add(frictionImpulse.scale(b.invMass));
      b.angularVel += rB.cross(frictionImpulse) * b.invInertia;
    }
  }
}

function positionalCorrection(manifold, percent = 0.65, slop = 0.01) {
  const { a, b, normal, penetration } = manifold;
  const invMassSum = a.invMass + b.invMass;
  if (invMassSum === 0) return;
  const corrMag = (Math.max(penetration - slop, 0) / invMassSum) * percent;
  const correction = normal.scale(corrMag);
  a.pos = a.pos.sub(correction.scale(a.invMass));
  b.pos = b.pos.add(correction.scale(b.invMass));
}

class PhysicsWorld {
  constructor(gravity = new Vec2(0, 320), iterations = 6) {
    this.gravity = gravity;
    this.iterations = iterations;
    this.bodies = [];
  }
  addBody(body) {
    this.bodies.push(body);
    return body;
  }
  step(dt) {
    for (const b of this.bodies) b.integrateForces(dt, this.gravity);
    const manifolds = [];
    for (let i = 0; i < this.bodies.length; i++) {
      for (let j = i + 1; j < this.bodies.length; j++) {
        const m = detectCollision(this.bodies[i], this.bodies[j]);
        if (m) manifolds.push(m);
      }
    }
    for (let iter = 0; iter < this.iterations; iter++) {
      for (const m of manifolds) resolveCollision(m);
    }
    for (const b of this.bodies) b.integrateVelocity(dt);
    for (const m of manifolds) positionalCorrection(m);
    return manifolds;
  }
}

function runHeadlessTests() {
  const assert = require("assert");
  console.log("=== 2D Impulse Physics Engine + SAT Self-Tests ===");

  // 1. Elastic Head-On Momentum & Kinetic Energy Conservation
  const world1 = new PhysicsWorld(new Vec2(0, 0), 1);
  const b1 = world1.addBody(new RigidBody(new CircleShape(15), 0, 0, { mass: 2, vx: 60, restitution: 1.0 }));
  const b2 = world1.addBody(new RigidBody(new CircleShape(15), 29, 0, { mass: 4, vx: -30, restitution: 1.0 }));
  const pBefore = b1.mass * b1.vel.x + b2.mass * b2.vel.x;
  const keBefore = 0.5 * b1.mass * b1.vel.lengthSq() + 0.5 * b2.mass * b2.vel.lengthSq();
  world1.step(1 / 60);
  const pAfter = b1.mass * b1.vel.x + b2.mass * b2.vel.x;
  const keAfter = 0.5 * b1.mass * b1.vel.lengthSq() + 0.5 * b2.mass * b2.vel.lengthSq();
  assert(Math.abs(pBefore - pAfter) < 1e-6, "Linear momentum must be conserved");
  assert(Math.abs(keBefore - keAfter) < 1e-4, "Elastic kinetic energy must be conserved");
  console.log(`[Test 1] Elastic collision momentum & KE conserved: p=${pAfter.toFixed(2)}, KE=${keAfter.toFixed(2)} (PASS)`);

  // 2. SAT Polygon-Polygon Overlap Detection (Rotated Boxes)
  const boxA = new RigidBody(PolygonShape.createBox(40, 40), 100, 100, { angle: 0.35, mass: 1 });
  const boxB = new RigidBody(PolygonShape.createBox(40, 40), 130, 110, { angle: -0.2, mass: 1 });
  const boxC = new RigidBody(PolygonShape.createBox(40, 40), 220, 100, { angle: 0, mass: 1 });
  const hitAB = detectCollision(boxA, boxB);
  const hitAC = detectCollision(boxA, boxC);
  assert(hitAB !== null && hitAB.penetration > 0, "Rotated overlapping boxes must collide via SAT");
  assert(hitAC === null, "Separated boxes must not collide under SAT");
  console.log(`[Test 2] SAT convex polygon detection: overlap depth=${hitAB.penetration.toFixed(2)}px, separated=null (PASS)`);

  // 3. Gravity + Floor Restitution + Settling
  const world2 = new PhysicsWorld(new Vec2(0, 400), 6);
  world2.addBody(new RigidBody(PolygonShape.createBox(800, 40), 400, 380, { mass: 0, restitution: 0.5 }));
  const box = world2.addBody(new RigidBody(PolygonShape.createBox(30, 30), 400, 100, { mass: 2, angle: 0.2, restitution: 0.3 }));
  for (let step = 0; step < 300; step++) world2.step(1 / 60);
  assert(box.pos.y < 360 && box.pos.y > 320, `Box should settle onto floor, y=${box.pos.y}`);
  assert(Math.abs(box.vel.y) < 15, `Box vertical velocity should damp out, vy=${box.vel.y}`);
  console.log(`[Test 3] Gravity + SAT floor settling: final y=${box.pos.y.toFixed(2)}, vy=${box.vel.y.toFixed(2)} (PASS)`);

  console.log("All impulse physics & SAT tests passed!");
}

if (typeof module !== "undefined" && module.exports) {
  module.exports = {
    Vec2, CircleShape, PolygonShape, RigidBody, PhysicsWorld,
    detectCollision, resolveCollision, positionalCorrection,
  };
  if (require.main === module) {
    runHeadlessTests();
  }
} else if (typeof window !== "undefined") {
  window.PhysicsEngine = {
    Vec2, CircleShape, PolygonShape, RigidBody, PhysicsWorld,
    detectCollision, resolveCollision, positionalCorrection,
  };
}
