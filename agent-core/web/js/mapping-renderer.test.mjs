import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { test } from 'node:test';
import { runInNewContext } from 'node:vm';

const source = readFileSync(new URL('./renderers/mapping.js', import.meta.url), 'utf8')
  .replace(/^import .*;$/gm, '').replace(/^export /gm, '');

function renderer() {
  const asVector = () => ({ set(...values) { this.values = values; } });
  const mapping = runInNewContext(source + '\nMappingRenderer;', {
    THREE: { Vector3: class { set() {} } }, ArrayBuffer, TextDecoder,
    LineGeometry: class { setPositions(points) { this.points = points; return this; } },
  });
  const geometry = {
    attributes: { position: {}, color: {} },
    setDrawRange(start, count) { this.count = count; },
  };
  const transform = { scale: asVector(), position: asVector(), updateMatrix() {
    this.matrix = this.position.values;
  } };
  return Object.assign(mapping, {
    _positions: new Float32Array(600),
    _colors: new Float32Array(600),
    _points: { geometry },
    _floorTransform: transform,
    _floor: { cells: [], instanceMatrix: {}, setMatrixAt(i, matrix) { this.cells[i] = matrix; } },
    _trajectory: { geometry: { dispose() {} } },
  });
}

function frame(points, meta, empty = false) {
  const trailer = meta ? new TextEncoder().encode(JSON.stringify(meta)) : null;
  const endOfPoints = 17 + points.length * 12;
  const buffer = new ArrayBuffer(endOfPoints + (trailer ? 4 + trailer.length : 0));
  const view = new DataView(buffer);
  view.setUint8(12, 3 | (trailer ? 4 : 0) | (empty ? 8 : 0));
  view.setUint32(13, points.length, true);
  points.flat().forEach((value, i) => view.setFloat32(17 + i * 4, value, true));
  if (trailer) {
    view.setUint32(endOfPoints, trailer.length, true);
    new Uint8Array(buffer, endOfPoints + 4).set(trailer);
  }
  return buffer;
}

const layers = {
  version: 3, resolution: 0.05, floor_points: 1, feature_points: 1,
  trajectory_points: 2, dynamic_obstacle_points: 1, live_cloud_points: 1,
};

test('A3 layers paint the ground separately and draw a continuous trajectory', () => {
  const map = renderer();
  map.onData(frame([
    [1, 2, 0], [3, 4, 0.25], [10, 10, 0.5],
    [1, 2, 0.125], [3, 4, 0.125], [5, 6, 0.5], [7, 8, 2],
  ], { ...layers, waypoint_marker_points: 1 }));
  assert.equal(map._floor.count, 1);
  assert.deepEqual(Array.from(map._floor.cells[0]), [1, 0, -2]);
  assert.equal(map._points.geometry.count, 4);
  assert.deepEqual(Array.from(map._positions.slice(9, 12)), [7, 2, -8]);
  assert.equal(map._trajectory.visible, true);
  assert.deepEqual(Array.from(map._trajectory.geometry.points), [1, 0.125, -2, 3, 0.125, -4]);

  map.onData(frame([], null, true));
  assert.equal(map._floor.count, 0);
  assert.equal(map._points.geometry.count, 0);
  assert.equal(map._trajectory.visible, false);
});

test('A3 frames without explicit marker counts still keep markers out of the path', () => {
  const map = renderer();
  const markers = Array.from({ length: 171 }, () => [10, 10, 0.5]);
  map.onData(frame([[1, 2, 0], [3, 4, 0.25], ...markers,
    [1, 2, 0.125], [3, 4, 0.125], [5, 6, 0.5], [7, 8, 2]],
  { ...layers, tags: [{ yaw: 0 }] }));
  assert.equal(map._points.geometry.count, 174);
  assert.deepEqual(Array.from(map._trajectory.geometry.points), [1, 0.125, -2, 3, 0.125, -4]);
});

test('unlayered XYZ frames still render the original cloud', () => {
  const map = renderer();
  map.onData(frame([[1, 2, 0.5], [3, 4, 2]]));
  assert.equal(map._floor.count, 0);
  assert.equal(map._points.geometry.count, 2);
  assert.equal(map._trajectory.visible, false);
  assert.deepEqual(Array.from(map._positions.slice(0, 6)), [1, 0.5, -2, 3, 2, -4]);
});
