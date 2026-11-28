import * as THREE from "./vendor/three/three.module.min.js";
import { STLLoader } from "./vendor/three/STLLoader.js";
import { OrbitControls } from "./vendor/three/OrbitControls.js";
import { cadKinematics } from "./cad-pose.mjs";
import { horizontalCommand } from "./gimbal.mjs";

const colors = {
  base: 0xa4b0bd, outer_frame: 0x798694, rocket_body: 0x338bbe,
  azimuth_stage: 0x536274, thrust_unit: 0xe2a471, balance_carriage: 0xd7c182,
};
const asset = (name) => new URL("./cad/" + name,import.meta.url).href;

export async function createCadView(canvas) {
  const response = await fetch(asset("assembly.json"));
  if (!response.ok) throw new Error("三维装配文件不可用");
  const definition = await response.json();
  const { jointAngles, carriagePosition, quaternion } = cadKinematics(definition);
  const scene = new THREE.Scene();
  const groups = new Map();
  const loader = new STLLoader();

  for (const body of definition.bodies) {
    const group = new THREE.Group();
    group.position.fromArray(body.position);
    group.quaternion.copy(quaternion(body.quaternion));
    groups.set(body.name,group);
    (groups.get(body.parent) || scene).add(group);
  }
  const meshes = await Promise.all(definition.bodies.map((body) => loader.loadAsync(asset(body.name + ".stl"))));
  definition.bodies.forEach((body,index) => {
    const material = new THREE.MeshStandardMaterial({ color: colors[body.name], roughness: 0.72 });
    groups.get(body.name).add(new THREE.Mesh(meshes[index],material));
  });

  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio,1.5));
  renderer.setClearColor(0x131c23);
  const camera = new THREE.PerspectiveCamera(39,1,0.01,8);
  camera.up.set(0,0,1);
  camera.position.set(0.85,-0.94,0.8);
  const controls = new OrbitControls(camera,canvas);
  controls.target.set(0,0,0.29);
  controls.minDistance = 0.4;
  controls.maxDistance = 3;
  controls.maxPolarAngle = Math.PI*0.93;
  controls.update();

  scene.add(new THREE.HemisphereLight(0xe1eef7,0x56616a,2));
  const key = new THREE.DirectionalLight(0xffead1,2.3);
  key.position.set(0.8,-1.3,1.7);
  scene.add(key);
  const grid = new THREE.GridHelper(1.4,14,0x586a75,0x32414d);
  grid.rotation.x = Math.PI/2;
  scene.add(grid);

  const bodyRef = new THREE.Group();
  bodyRef.quaternion.copy(quaternion(definition.bodyReference));
  groups.get("rocket_body").add(bodyRef);
  const center = new THREE.Mesh(new THREE.SphereGeometry(0.008,12,8),
    new THREE.MeshBasicMaterial({ color: 0x86eabf, depthTest: false }));
  center.renderOrder = 2;
  bodyRef.add(center);

  const arrow = new THREE.ArrowHelper(new THREE.Vector3(0,0,1),new THREE.Vector3(),0.13,0x62dfcf,0.021,0.012);
  scene.add(arrow);
  function render() {
    if (canvas.clientWidth === 0 || canvas.clientHeight === 0) return;
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    renderer.setSize(width,height,false);
    camera.aspect = width/height;
    camera.updateProjectionMatrix();
    renderer.render(scene,camera);
  }

  const axis = new THREE.Vector3();
  const rotation = new THREE.Quaternion();
  function update(state) {
    const angles = jointAngles(state);
    for (const body of definition.bodies) {
      const group = groups.get(body.name);
      group.quaternion.copy(quaternion(body.quaternion));
      if (body.axis && body.name !== "balance_carriage") {
        axis.fromArray(body.axis).normalize();
        group.quaternion.multiply(rotation.setFromAxisAngle(axis,angles[body.name] ?? 0));
      }
    }
    groups.get("balance_carriage").position.copy(carriagePosition(state));
    center.visible = !!state?.cg_valid;
    if (center.visible) center.position.fromArray(state.com_mm).multiplyScalar(0.001);
    arrow.visible = !!(state?.gimbal_enabled && state.geometry_set);
    if (arrow.visible) {
      scene.updateMatrixWorld(true);
      arrow.position.fromArray(definition.thrustPoint);
      groups.get("thrust_unit").localToWorld(arrow.position);
      const [azimuth,elevation] = state.gimbal_cmd_deg;
      const [x,y] = horizontalCommand(azimuth,elevation,state.gimbal_phase_deg);
      const up = Math.cos(THREE.MathUtils.degToRad(elevation));
      arrow.setDirection(axis.set(x,y,up).applyQuaternion(bodyRef.getWorldQuaternion(rotation)));
    }
    render();
  }

  controls.addEventListener("change",render);
  new ResizeObserver(render).observe(canvas);
  return { update };
}
