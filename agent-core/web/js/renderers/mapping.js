/**
 * mapping.js — 3D SLAM map renderer using Three.js.
 *
 * Receives full map snapshots at 1Hz from the driver (voxel-deduplicated).
 * Binary protocol (v2, 17-byte header):
 *   [float32 robot_x, robot_y, robot_yaw] (12 bytes)
 *   [uint8 flags]                          (1 byte: bit0=full_map, bit1=has_z, bit2=metadata, bit3=empty view)
 *   [uint32 num_points]                    (4 bytes)
 *   Body: [float32 x, y, z] × N           (if has_z, 12 bytes/point)
 *      or [float32 x, y] × N              (if !has_z, 8 bytes/point, z=0)
 *
 * Legacy protocol (16-byte header) still supported for backward compatibility.
 *
 * A3 v3 metadata follows the points as uint32 length + UTF-8 JSON.
 * Layered frames render a gray occupancy floor, obstacle cloud and path.
 * Unlayered frames keep the height-colored point cloud.
 * Supports free browsing (pan/rotate/zoom) and follow-robot mode toggle.
 */
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { Line2 } from 'three/addons/lines/Line2.js';
import { LineGeometry } from 'three/addons/lines/LineGeometry.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';

const MAX_POINTS = 80000;
const ROBOT_RADIUS = 0.15;
const TRAJECTORY_WIDTH = 0.10;

function readLayers(view, offset, count) {
  if (offset + 4 > view.byteLength) return null;
  const size = view.getUint32(offset, true);
  if (size > view.byteLength - offset - 4) return null;
  let meta;
  try {
    meta = JSON.parse(new TextDecoder().decode(new Uint8Array(view.buffer, offset + 4, size)));
  } catch {
    return null;
  }
  if (meta?.version !== 3 || !Number.isFinite(meta.resolution) || meta.resolution <= 0) return null;

  const { floor_points: floor, feature_points: features, trajectory_points: trail,
    dynamic_obstacle_points: obstacles, live_cloud_points: live } = meta;
  if (![floor, features, trail, obstacles, live].every(n => Number.isInteger(n) && n >= 0)) return null;

  let markers = meta.waypoint_marker_points;
  if (markers == null) {
    // Older A3 drivers encode 12×12 pillar samples plus 27 heading samples.
    markers = 0;
    for (const tag of Array.isArray(meta.tags) ? meta.tags : []) {
      const samples = 144 + (Number.isFinite(tag?.yaw) ? 27 : 0);
      if (markers + samples > 12000) break;
      markers += samples;
    }
    markers = Math.min(markers, count - floor - features - trail - obstacles - live);
  }
  if (!Number.isInteger(markers) || markers < 0 || floor + features + markers + trail + obstacles + live > count) {
    return null;
  }
  return { floor, features, markers, trail, obstacles, resolution: meta.resolution };
}

export const MappingRenderer = {
  name: 'mapping',
  canRender: (hint) => hint === 'sensor/mapping',

  _el: null,
  _renderer: null,
  _scene: null,
  _camera: null,
  _controls: null,
  _points: null,
  _positions: null,
  _colors: null,
  _robotMesh: null,
  _floor: null,
  _floorTransform: null,
  _trajectory: null,
  _raf: null,
  _ro: null,
  _followBtn: null,
  _followRobot: true,
  _robotPos: new THREE.Vector3(0, 0.2, 0),

  mount(container) {
    this._el = document.createElement('div');
    this._el.className = 'renderer-mapping';
    this._el.style.cssText = 'width:100%;height:100%;position:relative;overflow:hidden';
    container.appendChild(this._el);

    const w = this._el.clientWidth || 400;
    const h = this._el.clientHeight || 300;

    // Scene
    this._scene = new THREE.Scene();
    this._scene.background = new THREE.Color(0x000000);

    // Camera — isometric-ish starting angle
    this._camera = new THREE.PerspectiveCamera(60, w / h, 0.1, 500);
    this._camera.position.set(5, 8, 5);
    this._camera.lookAt(0, 0, 0);

    // Renderer
    this._renderer = new THREE.WebGLRenderer({ antialias: false });
    this._renderer.setSize(w, h);
    this._renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this._el.appendChild(this._renderer.domElement);

    // Controls — supports pan (right-click drag), rotate (left-click), zoom (scroll)
    this._controls = new OrbitControls(this._camera, this._renderer.domElement);
    this._controls.enableDamping = true;
    this._controls.dampingFactor = 0.1;
    this._controls.enablePan = true;
    this._controls.screenSpacePanning = true;

    // Disable follow when user interacts
    this._controls.addEventListener('start', () => {
      this._followRobot = false;
      this._updateFollowBtn();
    });

    // Point cloud geometry (pre-allocated)
    const geo = new THREE.BufferGeometry();
    this._positions = new Float32Array(MAX_POINTS * 3);
    this._colors = new Float32Array(MAX_POINTS * 3);
    geo.setAttribute('position', new THREE.BufferAttribute(this._positions, 3));
    geo.setAttribute('color', new THREE.BufferAttribute(this._colors, 3));
    geo.setDrawRange(0, 0);

    const mat = new THREE.PointsMaterial({
      size: 0.03,
      vertexColors: true,
      sizeAttenuation: true,
    });
    this._points = new THREE.Points(geo, mat);
    this._points.frustumCulled = false;
    this._scene.add(this._points);

    const floorGeo = new THREE.PlaneGeometry(1, 1);
    floorGeo.rotateX(-Math.PI / 2);
    this._floor = new THREE.InstancedMesh(
      floorGeo, new THREE.MeshBasicMaterial({ color: 0x8b9095 }), MAX_POINTS,
    );
    this._floor.count = 0;
    this._floor.frustumCulled = false;
    this._floor.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
    this._floorTransform = new THREE.Object3D();
    this._scene.add(this._floor);

    this._trajectory = new Line2(new LineGeometry(), new LineMaterial({
      color: 0x39ff14, worldUnits: true, linewidth: TRAJECTORY_WIDTH,
    }));
    this._trajectory.material.resolution.set(w, h);
    this._trajectory.frustumCulled = false;
    this._trajectory.visible = false;
    this._scene.add(this._trajectory);

    // Robot indicator — green cone pointing along +X
    const coneGeo = new THREE.ConeGeometry(ROBOT_RADIUS, 0.4, 8);
    coneGeo.rotateZ(-Math.PI / 2); // cone tip points along +X
    const coneMat = new THREE.MeshBasicMaterial({ color: 0x4DDB6A });
    this._robotMesh = new THREE.Mesh(coneGeo, coneMat);
    this._robotMesh.visible = false;
    this._scene.add(this._robotMesh);

    // Follow-robot toggle button
    this._followBtn = document.createElement('button');
    this._followBtn.style.cssText =
      'position:absolute;top:8px;right:8px;z-index:10;' +
      'width:28px;height:28px;border-radius:4px;border:1px solid rgba(255,255,255,0.3);' +
      'background:rgba(77,219,106,0.8);color:#fff;font-size:14px;cursor:pointer;' +
      'display:flex;align-items:center;justify-content:center;padding:0';
    this._followBtn.textContent = '\u2316'; // crosshair character
    this._followBtn.title = 'Follow robot / Free browse';
    this._followBtn.addEventListener('click', () => {
      this._followRobot = !this._followRobot;
      this._updateFollowBtn();
    });
    this._el.appendChild(this._followBtn);
    this._updateFollowBtn();

    // Resize observer
    this._ro = new ResizeObserver(() => this._resize());
    this._ro.observe(this._el);

    // Render loop
    const animate = () => {
      this._raf = requestAnimationFrame(animate);
      // Smooth follow robot
      if (this._followRobot && this._robotMesh.visible) {
        this._controls.target.lerp(this._robotPos, 0.05);
      }
      this._controls.update();
      this._renderer.render(this._scene, this._camera);
    };
    animate();
  },

  _updateFollowBtn() {
    if (!this._followBtn) return;
    this._followBtn.style.background = this._followRobot
      ? 'rgba(77,219,106,0.8)'
      : 'rgba(100,100,100,0.6)';
  },

  _resize() {
    if (!this._el || !this._renderer) return;
    const w = this._el.clientWidth || 400;
    const h = this._el.clientHeight || 300;
    this._camera.aspect = w / h;
    this._camera.updateProjectionMatrix();
    this._trajectory.material.resolution.set(w, h);
    this._renderer.setSize(w, h);
  },

  onData(buffer) {
    if (!(buffer instanceof ArrayBuffer)) return;

    const byteLen = buffer.byteLength;
    const view = new DataView(buffer);

    // Detect protocol version by header size
    let robotX, robotY, robotYaw, flags, numPoints, headerSize, hasZ;

    if (byteLen >= 17) {
      // Try new protocol: check if flags byte makes sense
      const possibleFlags = view.getUint8(12);
      const possibleNum = view.getUint32(13, true);

      // Heuristic: new protocol has flags with bit1 (has_z) set
      if ((possibleFlags & 0x02) !== 0) {
        // New protocol (has_z flag set)
        robotX = view.getFloat32(0, true);
        robotY = view.getFloat32(4, true);
        robotYaw = view.getFloat32(8, true);
        flags = possibleFlags;
        numPoints = possibleNum;
        headerSize = 17;
        hasZ = true;
      } else if (byteLen >= 16) {
        // Legacy protocol
        robotX = view.getFloat32(0, true);
        robotY = view.getFloat32(4, true);
        robotYaw = view.getFloat32(8, true);
        flags = 0;
        numPoints = view.getUint32(12, true);
        headerSize = 16;
        hasZ = false;
      } else {
        return;
      }
    } else if (byteLen >= 16) {
      // Legacy protocol
      robotX = view.getFloat32(0, true);
      robotY = view.getFloat32(4, true);
      robotYaw = view.getFloat32(8, true);
      flags = 0;
      numPoints = view.getUint32(12, true);
      headerSize = 16;
      hasZ = false;
    } else {
      return;
    }

    const bytesPerPoint = hasZ ? 12 : 8;
    const expectedBody = headerSize + numPoints * bytesPerPoint;
    if (byteLen < expectedBody) return;

    const count = Math.min(numPoints, MAX_POINTS);
    const layers = hasZ && (flags & 0x04) && numPoints <= MAX_POINTS
      ? readLayers(view, expectedBody, count) : null;
    const trailStart = layers ? layers.floor + layers.features + layers.markers : 0;
    const trailEnd = trailStart + (layers?.trail ?? 0);
    const trail = [];
    const floorTransform = this._floorTransform;
    if (layers) {
      floorTransform.scale.set(layers.resolution, 1, layers.resolution);
    }
    this._floor.count = layers?.floor ?? 0;

    let drawn = 0;

    // Parse points and compute Z range for coloring
    const pos = this._positions;
    let zMin = Infinity, zMax = -Infinity;

    for (let i = 0; i < count; i++) {
      const off = headerSize + i * bytesPerPoint;
      const x = view.getFloat32(off, true);
      const y = view.getFloat32(off + 4, true);
      const z = hasZ ? view.getFloat32(off + 8, true) : 0;

      if (layers && i < layers.floor) {
        floorTransform.position.set(x, z, -y);
        floorTransform.updateMatrix();
        this._floor.setMatrixAt(i, floorTransform.matrix);
        continue;
      }
      if (layers && i >= trailStart && i < trailEnd) {
        trail.push(x, z, -y);
        continue;
      }

      const idx = drawn++ * 3;
      // Map coordinate: x→x(right), z→y(up), -y→z(into screen)
      pos[idx] = x;
      pos[idx + 1] = z;
      pos[idx + 2] = -y;

      if (z < zMin) zMin = z;
      if (z > zMax) zMax = z;
    }

    if (this._floor.count) this._floor.instanceMatrix.needsUpdate = true;
    this._trajectory.visible = trail.length >= 6;
    if (this._trajectory.visible) {
      this._trajectory.geometry.dispose();
      this._trajectory.geometry = new LineGeometry().setPositions(trail);
    }

    const col = this._colors;
    const zRange = zMax - zMin;
    const zScale = zRange > 0.01 ? 1.0 / zRange : 1.0;

    for (let i = 0; i < drawn; i++) {
      const z = pos[i * 3 + 1]; // y in Three.js = height
      const t = hasZ ? (z - zMin) * zScale : 0.5;
      const idx = i * 3;
      if (layers) {
        const isWall = i < layers.features;
        const isWaypoint = !isWall && i < layers.features + layers.markers;
        const isLiveHit = !isWall && !isWaypoint && i < layers.features + layers.markers + layers.obstacles;
        const shade = isWall ? 0.58 : z > 0.12 ? 0.78 : 0.28;
        col[idx] = isWaypoint ? 0.22 : isLiveHit ? 1.0 : shade;
        col[idx + 1] = isWaypoint ? 0.65 : isLiveHit ? 0.30 : shade;
        col[idx + 2] = isWaypoint ? 1.0 : isLiveHit ? 0.05 : shade;
      } else {
        col[idx] = this._rainbowR(t);
        col[idx + 1] = this._rainbowG(t);
        col[idx + 2] = this._rainbowB(t);
      }
    }

    // Update geometry
    const geo = this._points.geometry;
    geo.attributes.position.needsUpdate = true;
    geo.attributes.color.needsUpdate = true;
    geo.setDrawRange(0, drawn);

    // Update robot position and orientation
    // Coordinate mapping: robot at (robotX, 0.2, -robotY)
    // Yaw: in original frame yaw=0 is +X, yaw=pi/2 is +Y
    // In Three.js: +X stays +X, +Y maps to -Z → rotation around Y axis = -yaw
    if (this._robotMesh) {
      this._robotMesh.visible = count > 0 || (flags & 0x08) === 0;
      this._robotMesh.position.set(robotX, 0.2, -robotY);
      this._robotMesh.rotation.set(0, -robotYaw, 0);
      this._robotPos.set(robotX, 0.2, -robotY);
    }
  },

  onDataSilent(buffer) {
    this.onData(buffer);
  },

  // Rainbow colormap: 0=red, 0.25=yellow, 0.5=green, 0.75=cyan/blue, 1.0=purple
  _rainbowR(t) {
    if (t < 0.25) return 1.0;
    if (t < 0.5) return 1.0 - (t - 0.25) * 4;
    if (t < 0.75) return 0.0;
    return (t - 0.75) * 4 * 0.7;
  },
  _rainbowG(t) {
    if (t < 0.25) return t * 4;
    if (t < 0.5) return 1.0;
    if (t < 0.75) return 1.0 - (t - 0.5) * 4;
    return 0.0;
  },
  _rainbowB(t) {
    if (t < 0.25) return 0.0;
    if (t < 0.5) return (t - 0.25) * 4;
    if (t < 0.75) return 1.0;
    return 1.0;
  },

  unmount() {
    this._ro?.disconnect();
    if (this._raf) cancelAnimationFrame(this._raf);
    this._controls?.dispose();
    this._points?.geometry?.dispose();
    this._points?.material?.dispose();
    this._floor?.dispose();
    this._floor?.geometry?.dispose();
    this._floor?.material?.dispose();
    this._trajectory?.geometry?.dispose();
    this._trajectory?.material?.dispose();
    this._robotMesh?.geometry?.dispose();
    this._robotMesh?.material?.dispose();
    // See PointCloudRenderer.unmount: release the context, not just buffers.
    this._renderer?.forceContextLoss();
    this._renderer?.dispose();
    this._followBtn?.remove();
    this._el?.remove();
    this._el = null;
    this._renderer = null;
    this._scene = null;
    this._camera = null;
    this._controls = null;
    this._points = null;
    this._robotMesh = null;
    this._floor = null;
    this._floorTransform = null;
    this._trajectory = null;
    this._positions = null;
    this._colors = null;
    this._followBtn = null;
  },
};
