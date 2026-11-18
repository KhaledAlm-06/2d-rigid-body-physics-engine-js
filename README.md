# How Physics Engines Work

- **Category:** Physics Engine
- **Language:** JavaScript (Node.js & HTML5 Canvas)
- **Original Tutorial:** [Build New Games — How Physics Engines Work](http://buildnewgames.com/gamephysics/)

## Overview

A complete 2D impulse-based rigid-body physics engine built from scratch in JavaScript with zero external dependencies. Supports rotating convex polygons, circles, restitution, Coulomb static/dynamic friction, and interactive HTML5 Canvas visualization alongside headless Node.js physics verification.

## Key Algorithms & Architecture

- **Separating Axis Theorem (SAT):** Tests candidate face normals across arbitrarily rotated convex polygons to detect overlap, extract the minimum penetration depth, and compute contact manifolds (`detectPolygonPolygon`, `detectCirclePolygon`, `detectCircleCircle`).
- **Rotational Impulse Resolution:** Resolves normal and tangential relative contact velocities including angular cross-product inertia terms ($r \times n$ and $r \times t$) plus Coulomb friction clamping.
- **Baumgarte Positional Correction:** Separates residual overlaps cleanly using inverse-mass-weighted linear slop correction (`positionalCorrection`).
- **Dual Mode (`main.js` + `index.html`):** Runs headless invariant checks in Node.js and animates real-time rigid bodies bouncing down angled ramps in the browser.

## How to Run

```bash
# Headless verification tests in Node.js
node main.js

# Browser simulation
# Open index.html in any modern web browser
```
