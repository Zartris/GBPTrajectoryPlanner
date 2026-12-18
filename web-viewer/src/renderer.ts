import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';
import type { SimulationStore } from './store';
import type {
  CameraPreset,
  LayerKey,
  LayerVisibility,
  Point3,
  RobotOrientation,
  RobotState,
  ViewerEdge,
  ViewerMap,
} from './types';

const ROBOT_COLORS = [0x3987e5, 0xd95926, 0x199e70, 0xc98500, 0xd55181, 0x0ca30c];
const WORLD_UP = new THREE.Vector3(0, 1, 0);
const MODEL_SCALE = 0.001;
const MODEL_ROTATION_X = -Math.PI / 2;
const CHASSIS_WIDTH = 0.9;
const CHASSIS_HEIGHT = 0.126;
const CHASSIS_LENGTH = 1.15;
const COLLISION_LIFETIME_MS = 3_000;
const TRACE_SAMPLE_LIMIT = 10_000;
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
  onAssetError: (message: string) => void;
}

export interface LayerRenderState {
  visible: boolean;
  objectCount: number;
  renderedObjectCount: number;
  vertexCount: number;
}

export interface ViewerRenderSnapshot {
  assets: {
    loaded: number;
    expected: number;
    ready: boolean;
    errors: string[];
  };
  layers: Record<LayerKey, LayerRenderState>;
  render: {
    calls: number;
    triangles: number;
    lines: number;
    points: number;
  };
  traceSamples: Record<number, number>;
}

interface FactorLink {
  start: Point3;
  end: Point3;
  distance: number;
}

export class FleetRenderer {
  private readonly renderer: THREE.WebGLRenderer;
  private readonly scene = new THREE.Scene();
  private readonly camera = new THREE.PerspectiveCamera(48, 1, 0.1, 2_000);
  private readonly controls: OrbitControls;
  private readonly raycaster = new THREE.Raycaster();
  private readonly pointer = new THREE.Vector2();
  private readonly stlLoader = new STLLoader();
  private readonly trackGroup = new THREE.Group();
  private readonly mainlineGroup = new THREE.Group();
  private readonly markerGroup = new THREE.Group();
  private readonly nodeGroup = new THREE.Group();
  private readonly edgeGroup = new THREE.Group();
  private readonly robotGroup = new THREE.Group();
  private readonly pathGroup = new THREE.Group();
  private readonly beliefGroup = new THREE.Group();
  private readonly factorGroup = new THREE.Group();
  private readonly uncertaintyGroup = new THREE.Group();
  private readonly traceGroup = new THREE.Group();
  private readonly communicationGroup = new THREE.Group();
  private readonly safetyDistanceGroup = new THREE.Group();
  private readonly colliderGroup = new THREE.Group();
  private readonly collisionGroup = new THREE.Group();
  private readonly grid: THREE.GridHelper;
  private readonly robotMeshes = new Map<number, THREE.Group>();
  private readonly communicationMeshes = new Map<
    number,
    THREE.LineLoop<THREE.BufferGeometry, THREE.LineBasicMaterial>
  >();
  private readonly colliderMeshes = new Map<number, THREE.LineSegments>();
  private readonly traceHistory = new Map<number, THREE.Vector3[]>();
  private readonly resizeObserver: ResizeObserver;
  private map: ViewerMap | null = null;
  private layers: LayerVisibility = {
    track: true,
    mainlines: true,
    markers: true,
    nodes: true,
    edges: true,
    robots: true,
    paths: true,
    beliefs: true,
    factors: true,
    uncertainty: false,
    traces: false,
    communication: false,
    safetyDistance: false,
    colliders: false,
    collisions: false,
    grid: false,
  };
  private animationFrame = 0;
  private running = true;
  private disposed = false;
  private follow = false;
  private lastStoreVersion = -1;
  private fpsWindowStarted = performance.now();
  private fpsFrames = 0;
  private mapCenter = new THREE.Vector3();
  private mapSpan = 20;
  private dSafe = 1.3;
  private activationRange = 3;
  private chassisGeometry: THREE.BufferGeometry | null = null;
  private loadedModels = 0;
  private readonly modelErrors: string[] = [];
  private pausedAt: number | null = null;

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
      this.mainlineGroup,
      this.markerGroup,
      this.nodeGroup,
      this.edgeGroup,
      this.robotGroup,
      this.pathGroup,
      this.beliefGroup,
      this.factorGroup,
      this.uncertaintyGroup,
      this.traceGroup,
      this.communicationGroup,
      this.safetyDistanceGroup,
      this.colliderGroup,
      this.collisionGroup,
    );
    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(canvas);
    canvas.addEventListener('click', this.onCanvasClick);
    this.resize();
    this.loadModels();
    this.animationFrame = requestAnimationFrame(this.frame);
  }

  setMap(map: ViewerMap): void {
    this.map = map;
    this.disposeChildren(this.nodeGroup);
    this.disposeChildren(this.edgeGroup);
    this.buildMap(map);
    this.frameMap();
    this.syncLayers();
  }

  setRangeParameters(dSafe: number, activationRange: number): void {
    this.dSafe = dSafe;
    this.activationRange = activationRange;
    this.rebuildCommunicationCircles();
    this.rebuildFactors();
    this.rebuildSafetyDistanceMarkers();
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

  renderSnapshot(): ViewerRenderSnapshot {
    return {
      assets: {
        loaded: this.loadedModels,
        expected: 4,
        ready: this.loadedModels === 4 && this.modelErrors.length === 0,
        errors: [...this.modelErrors],
      },
      layers: {
        track: this.layerState(this.trackGroup),
        mainlines: this.layerState(this.mainlineGroup),
        markers: this.layerState(this.markerGroup),
        nodes: this.layerState(this.nodeGroup),
        edges: this.layerState(this.edgeGroup),
        robots: this.layerState(this.robotGroup),
        paths: this.layerState(this.pathGroup),
        beliefs: this.layerState(this.beliefGroup),
        factors: this.layerState(this.factorGroup),
        uncertainty: this.layerState(this.uncertaintyGroup),
        traces: this.layerState(this.traceGroup),
        communication: this.layerState(this.communicationGroup),
        safetyDistance: this.layerState(this.safetyDistanceGroup),
        colliders: this.layerState(this.colliderGroup),
        collisions: this.layerState(this.collisionGroup),
        grid: this.layerState(this.grid),
      },
      render: {
        calls: this.renderer.info.render.calls,
        triangles: this.renderer.info.render.triangles,
        lines: this.renderer.info.render.lines,
        points: this.renderer.info.render.points,
      },
      traceSamples: Object.fromEntries(
        [...this.traceHistory.entries()].map(([robotId, points]) => [robotId, points.length]),
      ),
    };
  }

  resetCamera(): void {
    this.follow = false;
    this.camera.up.set(0, 1, 0);
    this.frameMap();
  }

  dispose(): void {
    this.running = false;
    this.disposed = true;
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
    this.chassisGeometry?.dispose();
    this.renderer.dispose();
  }

  private loadModels(): void {
    const loads = [
      this.loadEnvironmentModel(
        '/models/physical_track.stl',
        this.trackGroup,
        0x596170,
        0.82,
      ),
      this.loadEnvironmentModel(
        '/models/magnetic_mainlines.stl',
        this.mainlineGroup,
        0x1d3f99,
        0.62,
      ),
      this.loadEnvironmentModel(
        '/models/magnetic_markers.stl',
        this.markerGroup,
        0xe5c84b,
        0.72,
      ),
      this.loadChassisModel(),
    ];
    void Promise.all(loads).catch((error: unknown) => {
      const message = error instanceof Error ? error.message : 'Viewer model assets failed to load';
      this.modelErrors.push(message);
      this.options.onAssetError(message);
    });
  }

  private async loadEnvironmentModel(
    url: string,
    group: THREE.Group,
    color: number,
    opacity: number,
  ): Promise<void> {
    const geometry = await this.loadStl(url);
    if (this.disposed) {
      geometry.dispose();
      return;
    }
    geometry.computeVertexNormals();
    const mesh = new THREE.Mesh(
      geometry,
      new THREE.MeshStandardMaterial({
        color,
        transparent: opacity < 1,
        opacity,
        roughness: 0.78,
        metalness: 0.08,
        side: THREE.DoubleSide,
      }),
    );
    mesh.scale.setScalar(MODEL_SCALE);
    mesh.rotation.x = MODEL_ROTATION_X;
    group.add(mesh);
    this.loadedModels += 1;
  }

  private async loadChassisModel(): Promise<void> {
    const geometry = await this.loadStl('/models/chassis.stl');
    if (this.disposed) {
      geometry.dispose();
      return;
    }
    geometry.computeVertexNormals();
    this.chassisGeometry = geometry;
    this.loadedModels += 1;
    this.disposeChildren(this.robotGroup);
    this.disposeChildren(this.communicationGroup);
    this.disposeChildren(this.colliderGroup);
    this.robotMeshes.clear();
    this.communicationMeshes.clear();
    this.colliderMeshes.clear();
    this.syncRobotRoster();
  }

  private async loadStl(url: string): Promise<THREE.BufferGeometry> {
    try {
      return await this.stlLoader.loadAsync(url);
    } catch (error) {
      const cause = error instanceof Error ? error.message : String(error);
      throw new Error(`Failed to load ${url}: ${cause}`);
    }
  }

  private buildMap(map: ViewerMap): void {
    const allPoints: Point3[] = [];
    const edgeMaterial = new THREE.LineBasicMaterial({
      color: 0xe2c66f,
      transparent: true,
      opacity: 0.88,
    });
    for (const edge of map.edges) {
      const points = edge.points.map(([x, y, z]) => new THREE.Vector3(x, y + 0.035, z));
      if (points.length < 2) continue;
      allPoints.push(...edge.points);
      const route = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), edgeMaterial);
      this.edgeGroup.add(route);
    }

    for (const node of map.nodes) {
      allPoints.push(node.position);
      const [x, y, z] = node.position;
      const material = new THREE.MeshStandardMaterial({
        color: NODE_COLORS[node.kind],
        emissive: NODE_COLORS[node.kind],
        emissiveIntensity: 0.22,
        roughness: 0.6,
      });
      const marker = new THREE.Mesh(new THREE.SphereGeometry(0.16, 16, 12), material);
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
    this.mainlineGroup.visible = this.layers.mainlines;
    this.markerGroup.visible = this.layers.markers;
    this.nodeGroup.visible = this.layers.nodes;
    this.edgeGroup.visible = this.layers.edges;
    this.robotGroup.visible = this.layers.robots;
    this.pathGroup.visible = this.layers.paths;
    this.beliefGroup.visible = this.layers.beliefs;
    this.factorGroup.visible = this.layers.factors;
    this.uncertaintyGroup.visible = this.layers.uncertainty;
    this.traceGroup.visible = this.layers.traces;
    this.communicationGroup.visible = this.layers.communication;
    this.safetyDistanceGroup.visible = this.layers.safetyDistance;
    this.colliderGroup.visible = this.layers.colliders;
    this.collisionGroup.visible = this.layers.collisions;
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
    if (this.store.getVersion() !== this.lastStoreVersion) {
      this.lastStoreVersion = this.store.getVersion();
      this.syncSemanticState();
    }
    this.moveRobots();
    this.updateCollisionMarkers(now);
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
    this.recordTraceSamples();
    this.rebuildPaths();
    this.rebuildBeliefs();
    this.rebuildUncertaintyBars();
    this.rebuildFactors();
    this.rebuildSafetyDistanceMarkers();
    this.rebuildTraces();
    this.rebuildCollisions();
  }

  private syncRobotRoster(): void {
    const active = new Set(this.store.robots.keys());
    for (const [robotId, mesh] of this.robotMeshes) {
      if (active.has(robotId)) continue;
      this.removeRobotVisual(robotId, mesh);
    }
    for (const robotId of active) {
      if (this.robotMeshes.has(robotId)) continue;
      const visual = this.createRobotVisual(robotId);
      const communication = this.createCommunicationCircle(robotId);
      const collider = this.createCollider(robotId);
      this.robotMeshes.set(robotId, visual);
      this.communicationMeshes.set(robotId, communication);
      this.colliderMeshes.set(robotId, collider);
      this.robotGroup.add(visual);
      this.communicationGroup.add(communication);
      this.colliderGroup.add(collider);
    }
  }

  private createRobotVisual(robotId: number): THREE.Group {
    const color = this.colorForRobot(robotId);
    const geometry = this.chassisGeometry?.clone() ?? new THREE.BoxGeometry(
      CHASSIS_WIDTH,
      CHASSIS_HEIGHT,
      CHASSIS_LENGTH,
    ).translate(0, CHASSIS_HEIGHT / 2, 0);
    const chassis = new THREE.Mesh(
      geometry,
      new THREE.MeshStandardMaterial({
        color,
        emissive: color,
        emissiveIntensity: 0.18,
        roughness: 0.46,
        metalness: 0.12,
      }),
    );
    if (this.chassisGeometry) {
      chassis.scale.setScalar(MODEL_SCALE);
      chassis.rotation.x = MODEL_ROTATION_X;
    }
    const direction = new THREE.Mesh(
      new THREE.ConeGeometry(0.16, 0.34, 12),
      new THREE.MeshBasicMaterial({ color: 0xf7f8fa }),
    );
    direction.rotation.x = Math.PI / 2;
    direction.position.set(0, 0.18, 0.72);
    const group = new THREE.Group();
    group.add(chassis, direction);
    group.userData.robotId = robotId;
    chassis.userData.robotId = robotId;
    return group;
  }

  private createCommunicationCircle(
    robotId: number,
  ): THREE.LineLoop<THREE.BufferGeometry, THREE.LineBasicMaterial> {
    const points = this.communicationCirclePoints();
    const color = this.store.robots.get(robotId)?.ir_factor_count ? 0x4a9eff : 0x596176;
    return new THREE.LineLoop(
      new THREE.BufferGeometry().setFromPoints(points),
      new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.48 }),
    );
  }

  private createCollider(robotId: number): THREE.LineSegments {
    const box = new THREE.BoxGeometry(
      CHASSIS_WIDTH,
      CHASSIS_HEIGHT,
      CHASSIS_LENGTH,
    );
    const edges = new THREE.EdgesGeometry(box);
    box.dispose();
    return new THREE.LineSegments(
      edges,
      new THREE.LineBasicMaterial({ color: this.colorForRobot(robotId) }),
    );
  }

  private removeRobotVisual(robotId: number, mesh: THREE.Group): void {
    this.robotGroup.remove(mesh);
    this.disposeObject(mesh);
    this.robotMeshes.delete(robotId);
    const communication = this.communicationMeshes.get(robotId);
    if (communication) {
      this.communicationGroup.remove(communication);
      this.disposeObject(communication);
      this.communicationMeshes.delete(robotId);
    }
    const collider = this.colliderMeshes.get(robotId);
    if (collider) {
      this.colliderGroup.remove(collider);
      this.disposeObject(collider);
      this.colliderMeshes.delete(robotId);
    }
    this.traceHistory.delete(robotId);
  }

  private rebuildCommunicationCircles(): void {
    for (const robotId of [...this.communicationMeshes.keys()]) {
      const existing = this.communicationMeshes.get(robotId);
      if (!existing) continue;
      existing.geometry.dispose();
      existing.geometry = new THREE.BufferGeometry().setFromPoints(this.communicationCirclePoints());
    }
  }

  private communicationCirclePoints(): THREE.Vector3[] {
    const segments = 64;
    return Array.from({ length: segments }, (_, index) => {
      const angle = index / segments * Math.PI * 2;
      return new THREE.Vector3(
        Math.cos(angle) * this.activationRange,
        0,
        Math.sin(angle) * this.activationRange,
      );
    });
  }

  private moveRobots(): void {
    for (const [robotId, mesh] of this.robotMeshes) {
      const robot = this.store.robots.get(robotId);
      if (!robot) continue;
      const position = this.robotWorldPosition(robot);
      if (!position) continue;
      mesh.position.copy(position);
      const tangent = this.edgeTangent(robot);
      if (tangent) this.orientRobot(mesh, tangent);
      const selected = robotId === this.store.selectedRobot;
      mesh.scale.setScalar(selected ? 1.08 : 1);

      const communication = this.communicationMeshes.get(robotId);
      if (communication) {
        communication.position.set(position.x, position.y + 0.04, position.z);
        communication.material.color.setHex(robot.ir_factor_count > 0 ? 0x4a9eff : 0x596176);
      }
      const collider = this.colliderMeshes.get(robotId);
      if (collider) {
        collider.position.copy(position);
        collider.position.y += CHASSIS_HEIGHT / 2;
        collider.quaternion.copy(mesh.quaternion);
      }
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
      this.beliefGroup.add(new THREE.Points(
        geometry,
        new THREE.PointsMaterial({
          color: this.colorForRobot(robot.robot_id),
          size: 0.13,
          sizeAttenuation: true,
          transparent: true,
          opacity: 0.9,
        }),
      ));
    }
  }

  private rebuildUncertaintyBars(): void {
    this.disposeChildren(this.uncertaintyGroup);
    for (const robot of this.store.robots.values()) {
      const positions: number[] = [];
      for (let index = 0; index < robot.belief_means.length; index += 1) {
        const mean = robot.belief_means[index];
        const variance = robot.belief_vars[index];
        if (mean === undefined || variance === undefined) continue;
        const point = this.positionOnRoute(robot, mean);
        if (!point) continue;
        const height = THREE.MathUtils.clamp(Math.sqrt(Math.max(0, variance)), 0.01, 3);
        positions.push(point[0], point[1] + 0.18, point[2]);
        positions.push(point[0], point[1] + 0.18 + height, point[2]);
      }
      if (positions.length === 0) continue;
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
      this.uncertaintyGroup.add(new THREE.LineSegments(
        geometry,
        new THREE.LineBasicMaterial({
          color: this.colorForRobot(robot.robot_id),
          transparent: true,
          opacity: 0.62,
        }),
      ));
    }
  }

  private rebuildFactors(): void {
    this.disposeChildren(this.factorGroup);
    const positions: number[] = [];
    const colors: number[] = [];
    for (const link of this.collectFactorLinks()) {
      positions.push(...link.start, ...link.end);
      const color = this.factorColor(link.distance);
      colors.push(color.r, color.g, color.b, color.r, color.g, color.b);
    }
    if (positions.length === 0) return;
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    geometry.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
    this.factorGroup.add(new THREE.LineSegments(
      geometry,
      new THREE.LineBasicMaterial({
        vertexColors: true,
        transparent: true,
        opacity: 0.78,
      }),
    ));
  }

  private rebuildSafetyDistanceMarkers(): void {
    this.disposeChildren(this.safetyDistanceGroup);
    const links = this.collectFactorLinks();
    if (links.length === 0) return;
    const geometry = new THREE.SphereGeometry(0.1, 12, 8);
    const material = new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.65 });
    const markers = new THREE.InstancedMesh(geometry, material, links.length);
    const transform = new THREE.Object3D();
    for (let index = 0; index < links.length; index += 1) {
      const link = links[index];
      if (!link) continue;
      transform.position.set(
        (link.start[0] + link.end[0]) / 2,
        (link.start[1] + link.end[1]) / 2,
        (link.start[2] + link.end[2]) / 2,
      );
      transform.updateMatrix();
      markers.setMatrixAt(index, transform.matrix);
      markers.setColorAt(index, this.factorColor(link.distance));
    }
    markers.instanceMatrix.needsUpdate = true;
    if (markers.instanceColor) markers.instanceColor.needsUpdate = true;
    this.safetyDistanceGroup.add(markers);
  }

  private collectFactorLinks(): FactorLink[] {
    const robots = [...this.store.robots.values()].filter((robot) => robot.ir_factor_count > 0);
    const links: FactorLink[] = [];
    for (let leftIndex = 0; leftIndex < robots.length; leftIndex += 1) {
      const left = robots[leftIndex];
      if (!left) continue;
      for (let rightIndex = leftIndex + 1; rightIndex < robots.length; rightIndex += 1) {
        const right = robots[rightIndex];
        if (!right) continue;
        const active = new Set([...left.active_ir_timesteps, ...right.active_ir_timesteps]);
        const distance = this.distanceBetween(left.pos_3d, right.pos_3d);
        for (const timestep of active) {
          const leftMean = left.belief_means[timestep];
          const rightMean = right.belief_means[timestep];
          if (leftMean === undefined || rightMean === undefined) continue;
          const leftPoint = this.positionOnRoute(left, leftMean);
          const rightPoint = this.positionOnRoute(right, rightMean);
          if (!leftPoint || !rightPoint) continue;
          links.push({
            start: [leftPoint[0], leftPoint[1] + 0.26, leftPoint[2]],
            end: [rightPoint[0], rightPoint[1] + 0.26, rightPoint[2]],
            distance,
          });
        }
      }
    }
    return links;
  }

  private factorColor(distance: number): THREE.Color {
    const safe = this.dSafe > 0 ? this.dSafe : Number.EPSILON;
    const amount = THREE.MathUtils.clamp((distance - safe) / safe, 0, 1);
    if (amount < 0.5) {
      return new THREE.Color(1, amount * 2, 0);
    }
    return new THREE.Color(1 - (amount - 0.5) * 2, 1, 0);
  }

  private recordTraceSamples(): void {
    for (const robot of this.store.robots.values()) {
      const position = this.robotWorldPosition(robot);
      if (!position) continue;
      let history = this.traceHistory.get(robot.robot_id);
      if (!history) {
        history = [];
        this.traceHistory.set(robot.robot_id, history);
      }
      const previous = history.at(-1);
      if (!previous || previous.distanceToSquared(position) > 1e-6) {
        history.push(position.clone().add(new THREE.Vector3(0, 0.18, 0)));
        if (history.length > TRACE_SAMPLE_LIMIT) {
          history.splice(0, history.length - TRACE_SAMPLE_LIMIT);
        }
      }
    }
  }

  private rebuildTraces(): void {
    this.disposeChildren(this.traceGroup);
    for (const [robotId, history] of this.traceHistory) {
      if (history.length < 2) continue;
      this.traceGroup.add(new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(history),
        new THREE.LineBasicMaterial({
          color: this.colorForRobot(robotId),
          transparent: true,
          opacity: 0.74,
        }),
      ));
    }
  }

  private rebuildCollisions(): void {
    if (this.store.paused && this.collisionGroup.children.length > 0) return;
    this.disposeChildren(this.collisionGroup);
    const now = performance.now();
    for (const event of this.store.collisions.slice(-12)) {
      const age = now - event.receivedAt;
      if (age >= COLLISION_LIFETIME_MS) continue;
      const marker = new THREE.Mesh(
        new THREE.SphereGeometry(0.24, 16, 12),
        new THREE.MeshBasicMaterial({
          color: 0xe5484d,
          transparent: true,
          opacity: 0.72 * (1 - age / COLLISION_LIFETIME_MS),
          wireframe: true,
        }),
      );
      const [x, y, z] = event.pos;
      marker.position.set(x, y + 0.28, z);
      marker.userData.receivedAt = event.receivedAt;
      this.collisionGroup.add(marker);
    }
  }

  private updateCollisionMarkers(now: number): void {
    if (this.store.paused) {
      if (this.pausedAt === null) this.pausedAt = now;
      return;
    }
    if (this.pausedAt !== null) {
      const pausedFor = now - this.pausedAt;
      for (const marker of this.collisionGroup.children) {
        const receivedAt = marker.userData.receivedAt;
        if (typeof receivedAt === 'number') marker.userData.receivedAt = receivedAt + pausedFor;
      }
      this.pausedAt = null;
    }
    for (const marker of [...this.collisionGroup.children]) {
      if (!(marker instanceof THREE.Mesh)) continue;
      const receivedAt = marker.userData.receivedAt;
      if (typeof receivedAt !== 'number') continue;
      const remaining = 1 - (now - receivedAt) / COLLISION_LIFETIME_MS;
      if (remaining <= 0) {
        this.collisionGroup.remove(marker);
        this.disposeObject(marker);
        continue;
      }
      const material = marker.material;
      if (material instanceof THREE.MeshBasicMaterial) material.opacity = 0.72 * remaining;
    }
  }

  private edge(id: number): ViewerEdge | null {
    return this.map?.edges.find((candidate) => candidate.id === id) ?? null;
  }

  private robotWorldPosition(robot: RobotState): THREE.Vector3 | null {
    const point = this.positionOnEdge(robot.current_edge, robot.position_s);
    return point ? new THREE.Vector3(...point) : null;
  }

  private positionOnEdge(edgeId: number, arcLength: number): Point3 | null {
    const edge = this.edge(edgeId);
    if (!edge || edge.points.length === 0 || edge.length <= 0) return null;
    return this.interpolatePoints(edge.points, arcLength / edge.length);
  }

  private edgeTangent(robot: RobotState): THREE.Vector3 | null {
    const edge = this.edge(robot.current_edge);
    if (!edge || edge.points.length < 2 || edge.length <= 0) return null;
    const progress = THREE.MathUtils.clamp(robot.position_s / edge.length, 0, 1);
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
    mesh.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(right, up, forward));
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
      return this.interpolatePoints(edge.points, edge.length > 0 ? remaining / edge.length : 0);
    }
    const finalEdgeId = robot.planned_edges.at(-1);
    if (finalEdgeId === undefined) return null;
    return this.edge(finalEdgeId)?.points.at(-1) ?? null;
  }

  private interpolatePoints(points: Point3[], progress: number): Point3 | null {
    if (points.length === 0) return null;
    if (points.length === 1) return points[0] ?? null;
    const scaled = THREE.MathUtils.clamp(progress, 0, 1) * (points.length - 1);
    const lower = Math.floor(scaled);
    const upper = Math.min(points.length - 1, lower + 1);
    const start = points[lower];
    const end = points[upper];
    if (!start || !end) return null;
    const amount = scaled - lower;
    return [
      start[0] + (end[0] - start[0]) * amount,
      start[1] + (end[1] - start[1]) * amount,
      start[2] + (end[2] - start[2]) * amount,
    ];
  }

  private colorForRobot(robotId: number): number {
    return ROBOT_COLORS[robotId % ROBOT_COLORS.length] ?? ROBOT_COLORS[0] ?? 0x3987e5;
  }

  private distanceBetween(left: Point3, right: Point3): number {
    return Math.hypot(left[0] - right[0], left[1] - right[1], left[2] - right[2]);
  }

  private resize(): void {
    const width = this.canvas.clientWidth || 1;
    const height = this.canvas.clientHeight || 1;
    this.renderer.setSize(width, height, false);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
  }

  private layerState(root: THREE.Object3D): LayerRenderState {
    return {
      visible: root.visible,
      objectCount: this.drawableState(root, false).objectCount,
      renderedObjectCount: this.drawableState(root, true).objectCount,
      vertexCount: this.drawableState(root, true).vertexCount,
    };
  }

  private drawableState(
    root: THREE.Object3D,
    requireVisible: boolean,
  ): { objectCount: number; vertexCount: number } {
    let objectCount = 0;
    let vertexCount = 0;
    const visit = (object: THREE.Object3D): void => {
      if (requireVisible && !object.visible) return;
      if (
        object instanceof THREE.Mesh
        || object instanceof THREE.Line
        || object instanceof THREE.Points
      ) {
        objectCount += 1;
        const attribute = object.geometry.getAttribute('position');
        vertexCount += attribute?.count ?? 0;
      }
      for (const child of object.children) visit(child);
    };
    visit(root);
    return { objectCount, vertexCount };
  }

  private onCanvasClick = (event: MouseEvent): void => {
    const rect = this.canvas.getBoundingClientRect();
    this.pointer.set(
      (event.clientX - rect.left) / rect.width * 2 - 1,
      -((event.clientY - rect.top) / rect.height) * 2 + 1,
    );
    this.raycaster.setFromCamera(this.pointer, this.camera);
    if (!this.layers.robots) return;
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

  private disposeChildren(group: THREE.Object3D): void {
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
