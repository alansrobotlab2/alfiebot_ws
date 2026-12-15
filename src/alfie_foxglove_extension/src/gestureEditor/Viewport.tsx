// 3D view: Alfie built from the URDF's meshes (three.js), posed at the
// playhead. A faint second copy shows the live robot. Links named in a
// collision at the playhead turn red.

import { ReactElement, useEffect, useRef, useState } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { OBJLoader } from "three/examples/jsm/loaders/OBJLoader.js";

import { BLOCKING, Issue, Tree, Visual } from "./api";

const loader = new OBJLoader();
/** url -> the mesh's geometries; shared by every robot copy and panel. */
const meshCache = new Map<string, Promise<THREE.BufferGeometry[]>>();

async function loadMesh(url: string): Promise<THREE.BufferGeometry[]> {
  let geoms = meshCache.get(url);
  if (!geoms) {
    geoms = loader.loadAsync(url).then(
      (group) => {
        const out: THREE.BufferGeometry[] = [];
        group.traverse((o) => {
          if (o instanceof THREE.Mesh) {
            const g = o.geometry as THREE.BufferGeometry;
            g.computeVertexNormals();
            out.push(g);
          }
        });
        return out;
      },
      () => {
        meshCache.delete(url); // try again next time (the node may be back)
        return [];
      },
    );
    meshCache.set(url, geoms);
  }
  return await geoms;
}

const euler = (rpy: readonly number[]) =>
  new THREE.Euler(rpy[0] ?? 0, rpy[1] ?? 0, rpy[2] ?? 0, "ZYX");

/**
 * URDF colours are sRGB, as Foxglove's 3D panel reads them (three.js would take
 * plain numbers as linear and wash the near-black parts out to pale grey). The
 * darkest are lifted a little so the model still reads against the background.
 */
function liftColor(rgba: readonly number[]): THREE.Color {
  const [r = 0.5, g = 0.5, b = 0.5] = rgba.map((v) => Math.max(v, 0.1));
  return new THREE.Color().setRGB(r, g, b, THREE.SRGBColorSpace);
}

type RobotJoint = { group: THREE.Group; type: string; axis: THREE.Vector3 };
type RobotModel = {
  root: THREE.Group;
  joints: Record<string, RobotJoint>;
  links: Record<string, THREE.MeshStandardMaterial[]>;
};

/** Exported for tests: the robot as a three.js scene graph, unposed. */
export function buildRobot(
  tree: Tree,
  meshUrl: (file: string) => string,
  ghost: boolean,
): RobotModel {
  const root = new THREE.Group();
  root.rotation.x = -Math.PI / 2; // URDF z-up -> three y-up
  const rootLink = new THREE.Group();
  root.add(rootLink);
  const linkGroups: Record<string, THREE.Group> = { [tree.root]: rootLink };
  const joints: Record<string, RobotJoint> = {};
  const links: Record<string, THREE.MeshStandardMaterial[]> = {};
  const byParent = new Map<string, typeof tree.joints>();
  for (const j of tree.joints) {
    byParent.set(j.parent, [...(byParent.get(j.parent) ?? []), j]);
  }
  const stack = [tree.root];
  for (let parent = stack.pop(); parent != undefined; parent = stack.pop()) {
    const parentGroup = linkGroups[parent];
    for (const j of byParent.get(parent) ?? []) {
      const origin = new THREE.Group();
      origin.position.set(...j.xyz);
      origin.setRotationFromEuler(euler(j.rpy));
      const motion = new THREE.Group();
      origin.add(motion);
      parentGroup?.add(origin);
      linkGroups[j.child] = motion;
      joints[j.name] = {
        group: motion,
        type: j.type,
        axis: new THREE.Vector3(...j.axis).normalize(),
      };
      stack.push(j.child);
    }
  }
  for (const [name, visuals] of Object.entries(tree.links)) {
    const group = linkGroups[name];
    if (!group) {
      continue;
    }
    const mats: THREE.MeshStandardMaterial[] = [];
    links[name] = mats;
    for (const v of visuals) {
      addVisual(group, v, mats, meshUrl, ghost);
    }
  }
  return { root, joints, links };
}

function addVisual(
  group: THREE.Group,
  v: Visual,
  mats: THREE.MeshStandardMaterial[],
  meshUrl: (file: string) => string,
  ghost: boolean,
): void {
  const mat = new THREE.MeshStandardMaterial({
    // The live overlay is one light tint: in the URDF's own colours (mostly
    // near-black) it would vanish against the dark background at this opacity.
    color: ghost
      ? new THREE.Color().setRGB(0.75, 0.8, 0.88, THREE.SRGBColorSpace)
      : liftColor(v.color),
    metalness: 0.1,
    roughness: 0.75,
    transparent: ghost,
    opacity: ghost ? 0.18 : 1,
    depthWrite: !ghost,
  });
  mats.push(mat);
  const holder = new THREE.Group();
  holder.position.set(...v.xyz);
  holder.setRotationFromEuler(euler(v.rpy));
  holder.scale.set(...v.scale);
  group.add(holder);
  void loadMesh(meshUrl(v.mesh)).then((geoms) => {
    for (const geom of geoms) {
      holder.add(new THREE.Mesh(geom, mat));
    }
  });
}

export function applyPose(
  robot: RobotModel | undefined,
  tree: Tree,
  pose: Record<string, number[]> | undefined | null,
): void {
  if (!robot || !pose) {
    return;
  }
  const set = (name: string, value: number | undefined) => {
    const j = robot.joints[name];
    if (!j || value == undefined) {
      return;
    }
    if (j.type === "prismatic") {
      j.group.position.copy(j.axis.clone().multiplyScalar(value));
    } else {
      j.group.quaternion.setFromAxisAngle(j.axis, value);
    }
  };
  for (const [track, names] of Object.entries(tree.urdf_names)) {
    const q = pose[track];
    if (q) {
      names.forEach((n, i) => {
        set(n, q[i]);
      });
    }
  }
  for (const side of ["left", "right"]) {
    const gripper = pose[`${side}_arm`]?.[5];
    if (gripper != undefined) {
      set(`${side}_gripper_passive_joint`, -gripper);
    }
  }
}

function setHighlight(robot: RobotModel | undefined, names: ReadonlySet<string>): void {
  if (!robot) {
    return;
  }
  for (const [link, mats] of Object.entries(robot.links)) {
    const on = names.has(link);
    for (const m of mats) {
      m.emissive.setRGB(on ? 0.9 : 0, on ? 0.05 : 0, on ? 0.05 : 0);
    }
  }
}

/** The links a blocking issue at plan time t names ("right_hand_link into back_link"). */
export function issueLinks(issues: readonly Issue[], t: number, tree: Tree): Set<string> {
  const out = new Set<string>();
  for (const is of issues) {
    if (!BLOCKING.includes(is.kind) || t < is.t0 - 0.03 || t > is.t1 + 0.03) {
      continue;
    }
    if (is.kind === "arms") {
      for (const n of Object.keys(tree.links)) {
        if (/^(left|right)_(arm|wrist|hand|gripper)/.test(n)) {
          out.add(n);
        }
      }
      continue;
    }
    for (const word of is.what.split(/\s+/)) {
      if (tree.links[word]) {
        out.add(word);
      }
    }
  }
  return out;
}

type Scene = {
  main: RobotModel;
  ghost: RobotModel;
  scene: THREE.Scene;
  grid: THREE.GridHelper;
};

export function Viewport({
  tree,
  meshUrl,
  pose,
  live,
  showLive,
  highlight,
  dark,
}: {
  tree: Tree;
  meshUrl: (file: string) => string;
  pose: Record<string, number[]> | undefined;
  live: Record<string, number[]> | null | undefined;
  showLive: boolean;
  highlight: ReadonlySet<string>;
  dark: boolean;
}): ReactElement {
  const mount = useRef<HTMLDivElement>(null);
  const state = useRef<Scene | undefined>();
  const [noGl, setNoGl] = useState<string | undefined>();

  useEffect(() => {
    const el = mount.current;
    if (!el) {
      return undefined;
    }
    let renderer: THREE.WebGLRenderer;
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true });
    } catch (err) {
      // No WebGL: the rest of the editor still works, only this view is missing.
      setNoGl(err instanceof Error ? err.message : String(err));
      return undefined;
    }
    renderer.setPixelRatio(window.devicePixelRatio);
    el.appendChild(renderer.domElement);
    const scene = new THREE.Scene();
    const camera = new THREE.PerspectiveCamera(40, 1, 0.02, 20);
    camera.position.set(1.45, 1.1, 0.75);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.target.set(0.08, 0.68, 0);
    controls.update();
    scene.add(new THREE.HemisphereLight(0xffffff, 0x8890a0, 1.6));
    const sun = new THREE.DirectionalLight(0xffffff, 1.6);
    sun.position.set(2, 3, 1.5);
    scene.add(sun);
    const grid = new THREE.GridHelper(2, 20, 0x9aa3b2, 0xbcc3cf);
    scene.add(grid);
    const main = buildRobot(tree, meshUrl, false);
    const ghost = buildRobot(tree, meshUrl, true);
    ghost.root.visible = false;
    scene.add(main.root);
    scene.add(ghost.root);
    state.current = { main, ghost, scene, grid };

    const resize = () => {
      const w = el.clientWidth;
      const h = el.clientHeight;
      renderer.setSize(w, h);
      camera.aspect = w / Math.max(h, 1);
      camera.updateProjectionMatrix();
    };
    const ro = new ResizeObserver(resize);
    ro.observe(el);
    resize();
    renderer.setAnimationLoop(() => {
      renderer.render(scene, camera);
    });
    return () => {
      renderer.setAnimationLoop(null);
      ro.disconnect();
      controls.dispose();
      for (const robot of [main, ghost]) {
        for (const mats of Object.values(robot.links)) {
          mats.forEach((m) => {
            m.dispose();
          });
        }
      }
      renderer.dispose();
      el.removeChild(renderer.domElement);
      state.current = undefined;
    };
  }, [tree, meshUrl]);

  useEffect(() => {
    const s = state.current;
    if (!s) {
      return;
    }
    s.scene.background = new THREE.Color(dark ? "#1b2029" : "#dfe3ea");
    const gridMats = Array.isArray(s.grid.material) ? s.grid.material : [s.grid.material];
    for (const m of gridMats) {
      (m as THREE.LineBasicMaterial).color.set(dark ? "#3a4252" : "#bcc3cf");
    }
  }, [dark, tree, meshUrl]);

  useEffect(() => {
    applyPose(state.current?.main, tree, pose);
  }, [pose, tree, meshUrl]);

  useEffect(() => {
    const ghost = state.current?.ghost;
    if (!ghost) {
      return;
    }
    ghost.root.visible = showLive && live != undefined;
    if (showLive && live) {
      applyPose(ghost, tree, live);
    }
  }, [live, showLive, tree, meshUrl]);

  useEffect(() => {
    setHighlight(state.current?.main, highlight);
  }, [highlight, tree, meshUrl]);

  return (
    <div className="viewport" ref={mount}>
      {noGl != undefined && (
        <div className="nogl">
          No 3D view: this browser could not start WebGL ({noGl}). The timeline, keys and robot
          controls still work.
        </div>
      )}
    </div>
  );
}
