import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import type { SimulationStore } from './store';
import type {
  CameraPreset,
  LayerVisibility,
  Point3,
  RobotState,
  RobotOrientation,
  ViewerEdge,
  ViewerMap,
} from './types';

const ROBOT_COLORS = [0x3987e5, 0xd95926, 0x199e70, 0xc98500, 0xd55181, 0x0ca30c];
const WORLD_UP = new THREE.Vector3(0, 1, 0);
const NODE_COLORS = {
  waypoint: 0x8892b0,
  merge: 0x39c47d,
  divert: 0x4a9eff,
  charger: 0xf2b84b,
  toploader: 0xe8915a,
  discharge: 0xd55181,
};

interface RendererOptions {
  onSelect: (robotId: number | null) => void;
  onFps: (fps: number) => void;
}

export type CameraMode = 'orbit' | 'pan';

export interface CameraSnapshot {
  mode: CameraMode;
  following: boolean;
  position: [number, number, number];
  target: [number, number, number];
  up: [number, number, number];
}

export class FleetRenderer {
  private readonly renderer: THREE.WebGLRenderer;
  private readonly scene = new THREE.Scene();
  private readonly camera = new THREE.PerspectiveCamera(48, 1, 0.1, 2_000);
  private readonly controls: OrbitControls;
  private readonly raycaster = new THREE.Raycaster();
  private readonly pointer = new THREE.Vector2();
  private readonly trackGroup = new THREE.Group();
  private readonly nodeGroup = new THREE.Group();
  private readonly robotGroup = new THREE.Group();
  private readonly pathGroup = new THREE.Group();
  private readonly beliefGroup = new THREE.Group();
  private readonly factorGroup = new THREE.Group();
  private readonly collisionGroup = new THREE.Group();
  private readonly grid: THREE.GridHelper;
  private readonly robotMeshes = new Map<number, THREE.Group>();
  private readonly resizeObserver: ResizeObserver;
  private map: ViewerMap | null = null;
  private layers: LayerVisibility = {
    track: true,
    nodes: true,
    robots: true,
    paths: true,
    beliefs: true,
    factors: true,
    grid: true,
  };
  private animationFrame = 0;
  private running = true;
  private follow = false;
  private cameraMode: CameraMode = 'orbit';
  private lastStoreVersion = -1;
  private lastFrameAt = performance.now();
  private fpsWindowStarted = performance.now();
  private fpsFrames = 0;
  private mapCenter = new THREE.Vector3();
  private mapSpan = 20;

  constructor(
    private readonly canvas: HTMLCanvasElement,
    private readonly store: SimulationStore,
    private readonly options: RendererOptions,
  ) {
    this.renderer = new THREE.WebGLRenderer({
      canvas,
      antialias: true,
      powerPreference: 'high-performance',
    });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setClearColor(0x0a0e17, 1);
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;

    this.camera.position.set(14, 18, 20);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.07;
    this.controls.screenSpacePanning = true;
    this.controls.minDistance = 2;
    this.controls.maxDistance = 500;
    this.setCameraMode('orbit');

    const ambient = new THREE.HemisphereLight(0xb7c6e3, 0x111827, 2.2);
    const sun = new THREE.DirectionalLight(0xffffff, 2.8);
    sun.position.set(12, 24, 18);
    this.grid = new THREE.GridHelper(100, 100, 0x303849, 0x171d29);
    this.grid.material.opacity = 0.65;
    this.grid.material.transparent = true;

    this.scene.add(
      ambient,
      sun,
      this.grid,
      this.trackGroup,
      this.nodeGroup,
      this.robotGroup,
      this.pathGroup,
      this.beliefGroup,
      this.factorGroup,
      this.collisionGroup,
    );
    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(canvas);
    canvas.addEventListener('click', this.onCanvasClick);
    this.resize();
    this.animationFrame = requestAnimationFrame(this.frame);
  }

  setMap(map: ViewerMap): void {
    this.map = map;
    this.disposeChildren(this.trackGroup);
    this.disposeChildren(this.nodeGroup);
    this.buildMap(map);
    this.frameMap();
    this.syncLayers();
  }

  setLayers(layers: LayerVisibility): void {
    this.layers = layers;
    this.syncLayers();
  }

  setCameraPreset(preset: CameraPreset): void {
    this.follow = false;
    if (preset === 'top') {
      const distance = this.mapSpan * 0.9;
      this.camera.position.set(this.mapCenter.x, distance, this.mapCenter.z);
      this.camera.up.set(0, 0, -1);
      this.controls.target.copy(this.mapCenter);
    } else {
      this.frameMap();
    }
    this.controls.update();
  }

  setFollow(enabled: boolean): void {
    this.follow = enabled && this.store.selectedRobot !== null;
  }

  setCameraMode(mode: CameraMode): void {
    this.cameraMode = mode;
    if (mode === 'pan') this.follow = false;
    this.controls.mouseButtons.LEFT = mode === 'orbit' ? THREE.MOUSE.ROTATE : THREE.MOUSE.PAN;
    this.controls.mouseButtons.RIGHT = mode === 'orbit' ? THREE.MOUSE.PAN : THREE.MOUSE.ROTATE;
  }

  panCamera(horizontal: number, vertical: number): void {
    const distance = this.camera.position.distanceTo(this.controls.target);
    const amount = Math.max(this.mapSpan * 0.025, distance * 0.015);
    const right = new THREE.Vector3().setFromMatrixColumn(this.camera.matrix, 0);
    const up = new THREE.Vector3().setFromMatrixColumn(this.camera.matrix, 1);
    const offset = right.multiplyScalar(horizontal * amount)
      .add(up.multiplyScalar(vertical * amount));
    this.camera.position.add(offset);
    this.controls.target.add(offset);
    this.controls.update();
  }

  cameraSnapshot(): CameraSnapshot {
    return {
      mode: this.cameraMode,
      following: this.follow,
      position: this.camera.position.toArray(),
      target: this.controls.target.toArray(),
      up: this.camera.up.toArray(),
    };
  }

  robotOrientation(robotId: number): RobotOrientation | null {
    const robot = this.store.robots.get(robotId);
    if (!robot) return null;
    const tangent = this.edgeTangent(robot);
    if (!tangent) return null;
    const horizontal = Math.hypot(tangent.x, tangent.z);
    return {
      pitch: THREE.MathUtils.radToDeg(Math.atan2(tangent.y, horizontal)),
      yaw: THREE.MathUtils.radToDeg(Math.atan2(tangent.x, tangent.z)),
      roll: 0,
    };
  }

  resetCamera(): void {
    this.follow = false;
    this.setCameraMode('orbit');
    const enableDamping = this.controls.enableDamping;
    this.controls.enableDamping = false;
    this.controls.update();
    this.camera.up.set(0, 1, 0);
    this.frameMap();
    this.controls.enableDamping = enableDamping;
  }

  dispose(): void {
    this.running = false;
    cancelAnimationFrame(this.animationFrame);
    this.resizeObserver.disconnect();
    this.canvas.removeEventListener('click', this.onCanvasClick);
    this.controls.dispose();
    this.scene.traverse((object) => {
      if (object instanceof THREE.Mesh || object instanceof THREE.Line || object instanceof THREE.Points) {
        object.geometry.dispose();
        if (Array.isArray(object.material)) {
          for (const material of object.material) material.dispose();
        } else {
          object.material.dispose();
        }
      }
    });
    this.renderer.dispose();
  }

  private buildMap(map: ViewerMap): void {
    const allPoints: Point3[] = [];
    const trackMaterial = new THREE.MeshStandardMaterial({
      color: 0x2a3142,
      roughness: 0.82,
      metalness: 0.1,
    });
    const edgeMaterial = new THREE.LineBasicMaterial({
      color: 0xe2c66f,
      transparent: true,
      opacity: 0.88,
    });
    for (const edge of map.edges) {
      const points = edge.points.map(([x, y, z]) => new THREE.Vector3(x, y + 0.035, z));
      if (points.length < 2) continue;
      allPoints.push(...edge.points);
      const curve = new THREE.CatmullRomCurve3(points);
      const geometry = new THREE.TubeGeometry(curve, Math.max(12, edge.points.length), 0.075, 6, false);
      const track = new THREE.Mesh(geometry, trackMaterial);
      this.trackGroup.add(track);
      const route = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), edgeMaterial);
      this.trackGroup.add(route);
    }

    const nodeGeometry = new THREE.SphereGeometry(0.16, 16, 12);
    for (const node of map.nodes) {
      allPoints.push(node.position);
      const [x, y, z] = node.position;
      const material = new THREE.MeshStandardMaterial({
        color: NODE_COLORS[node.kind],
        emissive: NODE_COLORS[node.kind],
        emissiveIntensity: 0.22,
        roughness: 0.6,
      });
      const marker = new THREE.Mesh(nodeGeometry, material);
      marker.position.set(x, y + 0.12, z);
      marker.userData.nodeId = node.id;
      this.nodeGroup.add(marker);
    }

    if (allPoints.length === 0) return;
    const bounds = new THREE.Box3();
    for (const [x, y, z] of allPoints) bounds.expandByPoint(new THREE.Vector3(x, y, z));
    bounds.getCenter(this.mapCenter);
    const size = bounds.getSize(new THREE.Vector3());
    this.mapSpan = Math.max(5, size.x, size.z);
  }

  private syncLayers(): void {
    this.trackGroup.visible = this.layers.track;
    this.nodeGroup.visible = this.layers.nodes;
    this.robotGroup.visible = this.layers.robots;
    this.pathGroup.visible = this.layers.paths;
    this.beliefGroup.visible = this.layers.beliefs;
    this.factorGroup.visible = this.layers.factors;
    this.grid.visible = this.layers.grid;
  }

  private frameMap(): void {
    const distance = this.mapSpan * 1.2;
    this.camera.up.set(0, 1, 0);
    this.camera.position.set(
      this.mapCenter.x + distance * 0.38,
      distance * 0.66,
      this.mapCenter.z + distance,
    );
    this.controls.target.copy(this.mapCenter);
    this.controls.update();
  }

  private frame = (now: number): void => {
    if (!this.running) return;
    this.lastFrameAt = now;
    if (this.store.getVersion() !== this.lastStoreVersion) {
      this.lastStoreVersion = this.store.getVersion();
      this.syncSemanticState();
    }
    this.moveRobots();
    if (this.follow && this.store.selectedRobot !== null) {
      const selected = this.robotMeshes.get(this.store.selectedRobot);
      if (selected) {
        const delta = selected.position.clone().sub(this.controls.target);
        this.camera.position.add(delta);
        this.controls.target.copy(selected.position);
      }
    }
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
    this.fpsFrames += 1;
    const elapsed = now - this.fpsWindowStarted;
    if (elapsed >= 750) {
      this.options.onFps(Math.round(this.fpsFrames * 1_000 / elapsed));
      this.fpsWindowStarted = now;
      this.fpsFrames = 0;
    }
    this.animationFrame = requestAnimationFrame(this.frame);
  };

  private syncSemanticState(): void {
    this.syncRobotRoster();
    this.rebuildPaths();
    this.rebuildBeliefs();
    this.rebuildFactors();
    this.rebuildCollisions();
  }

  private syncRobotRoster(): void {
    const active = new Set(this.store.robots.keys());
    for (const [robotId, mesh] of this.robotMeshes) {
      if (active.has(robotId)) continue;
      this.robotGroup.remove(mesh);
      this.disposeObject(mesh);
      this.robotMeshes.delete(robotId);
    }
    for (const robotId of active) {
      if (this.robotMeshes.has(robotId)) continue;
      const color = this.colorForRobot(robotId);
      const chassis = new THREE.Mesh(
        new THREE.BoxGeometry(0.9, 0.16, 1.15),
        new THREE.MeshStandardMaterial({
          color,
          emissive: color,
          emissiveIntensity: 0.18,
          roughness: 0.46,
          metalness: 0.12,
        }),
      );
      const marker = new THREE.Mesh(
        new THREE.ConeGeometry(0.16, 0.34, 12),
        new THREE.MeshBasicMaterial({ color: 0xf7f8fa }),
      );
      marker.rotation.x = Math.PI / 2;
      marker.position.z = 0.74;
      const group = new THREE.Group();
      group.add(chassis, marker);
      group.userData.robotId = robotId;
      chassis.userData.robotId = robotId;
      this.robotGroup.add(group);
      this.robotMeshes.set(robotId, group);
    }
  }

  private moveRobots(): void {
    for (const [robotId, mesh] of this.robotMeshes) {
      const robot = this.store.robots.get(robotId);
      if (!robot) continue;
      const [x, y, z] = robot.pos_3d;
      mesh.position.set(x, y + 0.12, z);
      const tangent = this.edgeTangent(robot);
      if (tangent) this.orientRobot(mesh, tangent);
      const selected = robotId === this.store.selectedRobot;
      mesh.scale.setScalar(selected ? 1.08 : 1);
    }
  }

  private rebuildPaths(): void {
    this.disposeChildren(this.pathGroup);
    for (const robot of this.store.robots.values()) {
      const points: THREE.Vector3[] = [];
      let foundCurrent = false;
      for (const edgeId of robot.planned_edges) {
        if (edgeId === robot.current_edge) foundCurrent = true;
        if (!foundCurrent) continue;
        const edge = this.edge(edgeId);
        if (!edge) continue;
        for (const [x, y, z] of edge.points) points.push(new THREE.Vector3(x, y + 0.16, z));
      }
      if (points.length < 2) continue;
      const line = new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(points),
        new THREE.LineDashedMaterial({
          color: this.colorForRobot(robot.robot_id),
          dashSize: 0.28,
          gapSize: 0.2,
          transparent: true,
          opacity: 0.82,
        }),
      );
      line.computeLineDistances();
      this.pathGroup.add(line);
    }
  }

  private rebuildBeliefs(): void {
    this.disposeChildren(this.beliefGroup);
    for (const robot of this.store.robots.values()) {
      const positions: number[] = [];
      for (const mean of robot.belief_means) {
        const point = this.positionOnRoute(robot, mean);
        if (!point) continue;
        positions.push(point[0], point[1] + 0.24, point[2]);
      }
      if (positions.length === 0) continue;
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
      const points = new THREE.Points(
        geometry,
        new THREE.PointsMaterial({
          color: this.colorForRobot(robot.robot_id),
          size: 0.13,
          sizeAttenuation: true,
          transparent: true,
          opacity: 0.9,
        }),
      );
      this.beliefGroup.add(points);
    }
  }

  private rebuildFactors(): void {
    this.disposeChildren(this.factorGroup);
    const robots = [...this.store.robots.values()].filter((robot) => robot.ir_factor_count > 0);
    const positions: number[] = [];
    for (let leftIndex = 0; leftIndex < robots.length; leftIndex += 1) {
      const left = robots[leftIndex];
      if (!left) continue;
      for (let rightIndex = leftIndex + 1; rightIndex < robots.length; rightIndex += 1) {
        const right = robots[rightIndex];
        if (!right) continue;
        const active = new Set([...left.active_ir_timesteps, ...right.active_ir_timesteps]);
        for (const timestep of active) {
          const leftMean = left.belief_means[timestep];
          const rightMean = right.belief_means[timestep];
          if (leftMean === undefined || rightMean === undefined) continue;
          const leftPoint = this.positionOnRoute(left, leftMean);
          const rightPoint = this.positionOnRoute(right, rightMean);
          if (!leftPoint || !rightPoint) continue;
          positions.push(
            leftPoint[0], leftPoint[1] + 0.26, leftPoint[2],
            rightPoint[0], rightPoint[1] + 0.26, rightPoint[2],
          );
        }
      }
    }
    if (positions.length === 0) return;
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    this.factorGroup.add(new THREE.LineSegments(
      geometry,
      new THREE.LineBasicMaterial({ color: 0xe8915a, transparent: true, opacity: 0.78 }),
    ));
  }

  private rebuildCollisions(): void {
    this.disposeChildren(this.collisionGroup);
    const geometry = new THREE.SphereGeometry(0.24, 16, 12);
    for (const event of this.store.collisions.slice(-6)) {
      const material = new THREE.MeshBasicMaterial({
        color: 0xe5484d,
        transparent: true,
        opacity: 0.7,
        wireframe: true,
      });
      const marker = new THREE.Mesh(geometry, material);
      const [x, y, z] = event.pos;
      marker.position.set(x, y + 0.28, z);
      this.collisionGroup.add(marker);
    }
  }

  private edge(id: number): ViewerEdge | null {
    return this.map?.edges.find((candidate) => candidate.id === id) ?? null;
  }

  private edgeTangent(robot: RobotState): THREE.Vector3 | null {
    const edge = this.edge(robot.current_edge);
    if (!edge || edge.points.length < 2 || edge.length <= 0) return null;
    const progress = Math.max(0, Math.min(1, robot.position_s / edge.length));
    const scaled = progress * (edge.points.length - 1);
    const index = Math.min(edge.points.length - 2, Math.floor(scaled));
    const start = edge.points[index];
    const end = edge.points[index + 1];
    if (!start || !end) return null;
    const tangent = new THREE.Vector3(
      end[0] - start[0],
      end[1] - start[1],
      end[2] - start[2],
    );
    if (tangent.lengthSq() < 1e-10) return null;
    return tangent.normalize();
  }

  private orientRobot(mesh: THREE.Group, tangent: THREE.Vector3): void {
    const forward = tangent.clone().normalize();
    const right = new THREE.Vector3().crossVectors(WORLD_UP, forward);
    if (right.lengthSq() < 1e-10) right.set(1, 0, 0);
    right.normalize();
    const up = new THREE.Vector3().crossVectors(forward, right).normalize();
    const basis = new THREE.Matrix4().makeBasis(right, up, forward);
    mesh.quaternion.setFromRotationMatrix(basis);
  }

  private positionOnRoute(robot: RobotState, arcLength: number): Point3 | null {
    let remaining = arcLength;
    for (const edgeId of robot.planned_edges) {
      const edge = this.edge(edgeId);
      if (!edge) continue;
      if (remaining > edge.length) {
        remaining -= edge.length;
        continue;
      }
      if (edge.points.length === 0 || edge.length <= 0) return null;
      const progress = Math.max(0, Math.min(1, remaining / edge.length));
      const scaled = progress * (edge.points.length - 1);
      const lower = Math.floor(scaled);
      const upper = Math.min(edge.points.length - 1, lower + 1);
      const start = edge.points[lower];
      const end = edge.points[upper];
      if (!start || !end) return null;
      const amount = scaled - lower;
      return [
        start[0] + (end[0] - start[0]) * amount,
        start[1] + (end[1] - start[1]) * amount,
        start[2] + (end[2] - start[2]) * amount,
      ];
    }
    const finalEdgeId = robot.planned_edges.at(-1);
    if (finalEdgeId === undefined) return null;
    return this.edge(finalEdgeId)?.points.at(-1) ?? null;
  }

  private colorForRobot(robotId: number): number {
    return ROBOT_COLORS[robotId % ROBOT_COLORS.length] ?? ROBOT_COLORS[0] ?? 0x3987e5;
  }

  private resize(): void {
    const width = this.canvas.clientWidth || 1;
    const height = this.canvas.clientHeight || 1;
    this.renderer.setSize(width, height, false);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
  }

  private onCanvasClick = (event: MouseEvent): void => {
    const rect = this.canvas.getBoundingClientRect();
    this.pointer.set(
      (event.clientX - rect.left) / rect.width * 2 - 1,
      -((event.clientY - rect.top) / rect.height) * 2 + 1,
    );
    this.raycaster.setFromCamera(this.pointer, this.camera);
    const hit = this.raycaster.intersectObjects([...this.robotMeshes.values()], true)[0];
    if (!hit) {
      this.options.onSelect(null);
      return;
    }
    let object: THREE.Object3D | null = hit.object;
    while (object) {
      const robotId = object.userData.robotId;
      if (typeof robotId === 'number') {
        this.options.onSelect(robotId);
        return;
      }
      object = object.parent;
    }
  };

  private disposeChildren(group: THREE.Group): void {
    for (const child of [...group.children]) {
      group.remove(child);
      this.disposeObject(child);
    }
  }

  private disposeObject(object: THREE.Object3D): void {
    object.traverse((child) => {
      if (child instanceof THREE.Mesh || child instanceof THREE.Line || child instanceof THREE.Points) {
        child.geometry.dispose();
        if (Array.isArray(child.material)) {
          for (const material of child.material) material.dispose();
        } else {
          child.material.dispose();
        }
      }
    });
  }
}
