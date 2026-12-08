import * as THREE from "three";
import { OrbitControls } from "three/addons/OrbitControls.js";
import { STLLoader } from "three/addons/STLLoader.js";
import { initKit, fatal, spreadLabels } from "./kit/kit.js";
import { initWinder } from "./winder.js";

const $ = (id) => document.getElementById(id);
const DEG = Math.PI / 180;
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

const VIEWS = [
  { name: "Front three-quarter", dir: [0.45, -0.86, 0.58], distMul: 1.68 },
  { name: "Top",                 dir: [0.001, -0.02, 1.0], distMul: 1.55 },
  { name: "Front",               dir: [0.0, -1.0, 0.14],   distMul: 1.65 },
  { name: "Side",                dir: [1.0, 0.0, 0.18],    distMul: 1.65 },
  { name: "AF-6212 close-up",    dir: [0.42, -0.84, 0.42], distMul: 2.35, focus: "af6212" },
  { name: "AF-4408 close-up",    dir: [0.42, -0.84, 0.42], distMul: 2.35, focus: "af4408" },
  { name: "Winder close-up",     dir: [0.46, -0.84, 0.56], distMul: 1.44, focus: "winder" },
];

const state = {
  assembly: "all",
  view: 0,
  colorMode: "Reference",
  explode: 0,
  section: "none",
  labels: true,
  xray: false,
  spin: false,
  spinMotors: false,
  selected: null,
  isolated: null,
};

const records = [];
const byName = new Map();
const callouts = [];
let manifest, kit, scene, camera, renderer, controls, winder3D, motors3D;
const assemblyGroup = new THREE.Group();
const clipPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);

function materialProfile(matName) {
  const m = String(matName || "").toLowerCase();
  if (m.includes("copper")) return { metalness: 0.62, roughness: 0.28, matColor: "#d97724" };
  if (m.includes("chrome")) return { metalness: 0.68, roughness: 0.22, matColor: "#e2e8f0" };
  if (m.includes("stainless")) return { metalness: 0.64, roughness: 0.24, matColor: "#cbd5e1" };
  if (m.includes("steel")) return { metalness: 0.58, roughness: 0.30, matColor: "#94a3b8" };
  if (m.includes("aluminum") || m.includes("alu")) return { metalness: 0.52, roughness: 0.28, matColor: "#f97316" };
  if (m.includes("neodymium") || m.includes("n52")) return { metalness: 0.68, roughness: 0.20, matColor: "#93c5fd" };
  if (m.includes("cf-petg")) return { metalness: 0.14, roughness: 0.56, matColor: "#334155" };
  if (m.includes("proxy")) return { metalness: 0.15, roughness: 0.55, matColor: "#facc15" };
  return { metalness: 0.14, roughness: 0.48, matColor: "#eab308" };
}

async function boot() {
  try {
    const resp = await fetch("manifest.json");
    if (!resp.ok) throw new Error(`manifest.json HTTP ${resp.status}`);
    manifest = await resp.json();

    if ($("hdr-summary")) $("hdr-summary").textContent = manifest.summary || "";
    if ($("eyebrow")) $("eyebrow").textContent = manifest.eyebrow || "";
    if ($("stage-title")) $("stage-title").textContent = manifest.title || "Drone Motor Lab";

    setupScene();
    await loadParts();
    motors3D = await createMotors3D();
    winder3D = createWinder3D();
    setupKit();
    setupCallouts();
    wireModelTab();
    wirePartsTab();
    wireChecksTab();
    wireChecklistTab();
    initWinder(manifest, winder3D);

    applyLook();
    setView(0);
    frame();
    kit.ready();
    animate();
  } catch (err) {
    console.error("Viewer boot failed:", err);
    fatal(`The viewer could not start: ${err && err.message ? err.message : String(err)}`);
  }
}

function setupScene() {
  const stage = $("stage");
  const container = $("scene") || stage;
  const w = Math.max(300, stage.clientWidth || window.innerWidth - 340);
  const h = Math.max(300, stage.clientHeight || window.innerHeight - 52);

  renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(w, h);
  renderer.localClippingEnabled = true;
  renderer.setClearColor(0x0b1017, 1);
  container.innerHTML = "";
  container.appendChild(renderer.domElement);

  scene = new THREE.Scene();
  scene.background = new THREE.Color(0x0b1017);
  scene.add(assemblyGroup);

  camera = new THREE.PerspectiveCamera(42, w / h, 0.5, 5000);
  camera.position.set(180, -280, 190);

  controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.autoRotateSpeed = 1.4;

  scene.add(new THREE.HemisphereLight(0xdbeafe, 0x263142, 0.95));
  const key = new THREE.DirectionalLight(0xfff4e6, 1.45);
  key.position.set(240, -260, 360);
  scene.add(key);
  const fill = new THREE.DirectionalLight(0xdbeafe, 0.65);
  fill.position.set(-220, -240, 140);
  scene.add(fill);
  const rim = new THREE.DirectionalLight(0x6699dd, 0.7);
  rim.position.set(-240, 220, 140);
  scene.add(rim);

  const grid = new THREE.GridHelper(640, 64, 0x2a364a, 0x18212e);
  grid.rotation.x = Math.PI / 2;
  grid.position.set(60, 0, -4);
  scene.add(grid);

  new ResizeObserver(() => {
    const nw = Math.max(200, stage.clientWidth);
    const nh = Math.max(200, stage.clientHeight);
    renderer.setSize(nw, nh);
    camera.aspect = nw / nh;
    camera.updateProjectionMatrix();
    frame();
  }).observe(stage);

  // Raycast part picking
  const raycaster = new THREE.Raycaster();
  const pointer = new THREE.Vector2();
  const tip = $("tip");
  let downAt = null;

  function pick(ev) {
    const r = renderer.domElement.getBoundingClientRect();
    pointer.set(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1);
    raycaster.setFromCamera(pointer, camera);
    const hits = raycaster.intersectObjects(assemblyGroup.children, false).filter((hit) => hit.object.visible);
    return hits[0]?.object?.userData?.name || null;
  }

  renderer.domElement.addEventListener("pointerdown", (e) => { downAt = [e.clientX, e.clientY]; });
  renderer.domElement.addEventListener("pointerup", (e) => {
    if (!downAt || Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) > 5) return;
    select(pick(e));
  });
  renderer.domElement.addEventListener("pointermove", (e) => {
    if (!tip) return;
    if (e.buttons) { tip.hidden = true; return; }
    const name = pick(e);
    if (!name) { tip.hidden = true; return; }
    const rec = byName.get(name);
    tip.textContent = rec ? `${rec.item.label} · ${rec.item.mass_g.toFixed(1)} g` : name;
    const sr = stage.getBoundingClientRect();
    tip.style.left = `${e.clientX - sr.left + 12}px`;
    tip.style.top = `${e.clientY - sr.top - 10}px`;
    tip.hidden = false;
  });
  renderer.domElement.addEventListener("pointerleave", () => { if (tip) tip.hidden = true; });
}

async function loadParts() {
  const loader = new STLLoader();
  await Promise.all((manifest.parts || []).map((item) => new Promise((resolve, reject) => {
    loader.load(item.stl, (geom) => {
      geom.computeVertexNormals();
      const prof = materialProfile(item.material);
      const mat = new THREE.MeshStandardMaterial({
        color: new THREE.Color(item.color || "#64748b"),
        metalness: prof.metalness,
        roughness: prof.roughness,
      });
      const mesh = new THREE.Mesh(geom, mat);
      const pos = item.pos || [0, 0, 0];
      const rot = item.rot || [0, 0, 0];
      mesh.position.set(pos[0], pos[1], pos[2]);
      mesh.rotation.set(rot[0] * DEG, rot[1] * DEG, rot[2] * DEG);
      mesh.userData = { name: item.name, item };
      assemblyGroup.add(mesh);

      const baseRot = new THREE.Euler(rot[0] * DEG, rot[1] * DEG, rot[2] * DEG);
      const rec = {
        item,
        mesh,
        prof,
        basePos: new THREE.Vector3(pos[0], pos[1], pos[2]),
        baseRot,
        baseQuat: new THREE.Quaternion().setFromEuler(baseRot),
        explodeVec: new THREE.Vector3(...(item.explode || [0, 0, 0])),
        hidden: false,
      };
      records.push(rec);
      byName.set(item.name, rec);
      resolve();
    }, undefined, (err) => reject(new Error(`Failed to load ${item.stl}: ${err}`)));
  })));
}

// ---------------------------------------------------------------------------
// Complete 3D Axial-Flux Motor Hardware & Live Spin Engine
//   - Instances 24x N52 beveled magnets per motor (12 bottom + 12 top) with
//     alternating Red (N) / Blue (S) airgap-facing polarity rings
//   - Renders 3-phase silicone ESC leads (U red, V yellow, W blue) + 3.5 mm
//     gold bullet connectors emerging from 180 deg stator slot through mount
//   - Smooth live Z-axis rotation of the complete rotor/magnet/shaft/prop stack
// ---------------------------------------------------------------------------
async function createMotors3D() {
  const loader = new STLLoader();
  const rootGroup = new THREE.Group();
  rootGroup.name = "motors-hardware-3d";
  scene.add(rootGroup);

  const rotorTokens = ["rotor", "flux_ring", "hw_shaft", "bearing_spacer", "prop_hub", "hw_prop_nut"];
  const phaseDefs = [
    { dy: -2.0, color: 0xdc2626 }, // Phase U (Red)
    { dy:  0.0, color: 0xeab308 }, // Phase V (Yellow)
    { dy:  2.0, color: 0x2563eb }, // Phase W (Blue)
  ];

  const rigs = [];
  const entries = Object.entries(manifest.motor_assemblies || {});

  await Promise.all(entries.map(([asmId, ma]) => new Promise((resolve, reject) => {
    loader.load(ma.magnet_stl, (magGeom) => {
      magGeom.computeVertexNormals();
      const asmGroup = new THREE.Group();
      asmGroup.name = `motor-hw-${asmId}`;
      rootGroup.add(asmGroup);

      const cx = ma.center_xy[0];
      const cy = ma.center_xy[1];
      const pcdR = ma.magnet_pcd_r;
      const magN = ma.magnet_count || 12;
      const magDia = ma.magnet_dia || 10.0;
      const magT = ma.magnet_t || 4.0;

      const nickelMat = new THREE.MeshStandardMaterial({ color: 0xdbeafe, metalness: 0.68, roughness: 0.20 });
      const northMat = new THREE.MeshStandardMaterial({ color: 0xef4444, metalness: 0.25, roughness: 0.35 });
      const southMat = new THREE.MeshStandardMaterial({ color: 0x3b82f6, metalness: 0.25, roughness: 0.35 });
      const goldMat = new THREE.MeshStandardMaterial({ color: 0xf5b942, metalness: 0.68, roughness: 0.22 });
      const shrinkMat = new THREE.MeshStandardMaterial({ color: 0x111827, metalness: 0.1, roughness: 0.72 });
      const allMats = [nickelMat, northMat, southMat, goldMat, shrinkMat];

      const ringGeo = new THREE.TorusGeometry(magDia * 0.34, Math.max(0.22, magDia * 0.03), 8, 24);

      function makeMagnetRing(zBase, isTop) {
        const g = new THREE.Group();
        g.position.set(cx, cy, zBase);
        for (let i = 0; i < magN; i++) {
          const ang = (i * 2 * Math.PI) / magN;
          const mx = pcdR * Math.cos(ang);
          const my = pcdR * Math.sin(ang);
          const magMesh = new THREE.Mesh(magGeom, nickelMat);
          magMesh.position.set(mx, my, 0);
          g.add(magMesh);

          const isNorth = isTop ? (i % 2 === 1) : (i % 2 === 0);
          const polRing = new THREE.Mesh(ringGeo, isNorth ? northMat : southMat);
          polRing.position.set(mx, my, isTop ? -0.06 : magT + 0.06);
          g.add(polRing);
        }
        asmGroup.add(g);
        return g;
      }

      const botMagRing = makeMagnetRing(ma.z_mag_bot, false);
      const topMagRing = makeMagnetRing(ma.z_mag_top, true);

      // 3-Phase Silicone ESC Leads + 3.5 mm Gold Bullet Connectors
      const escLeadsGroup = new THREE.Group();
      asmGroup.add(escLeadsGroup);
      const wireRadius = Math.max(0.55, (ma.wire_dia || 1.0) * 0.65);
      const shrinkGeo = new THREE.CylinderGeometry(1.55, 1.55, 3.2, 14);
      const bulletGeo = new THREE.CylinderGeometry(1.75, 1.75, 6.2, 16);
      const tipGeo = new THREE.SphereGeometry(1.75, 12, 8);

      for (const ph of phaseDefs) {
        const wireMat = new THREE.MeshStandardMaterial({ color: ph.color, metalness: 0.08, roughness: 0.62 });
        allMats.push(wireMat);

        const y0 = cy + ph.dy;
        const yEnd = cy + ph.dy * 1.55;
        const zEnd = 4.2;
        const curve = new THREE.CatmullRomCurve3([
          new THREE.Vector3(ma.wire_exit_x + 0.3, y0, ma.wire_exit_z),
          new THREE.Vector3(ma.wire_saddle_x + 0.4, y0, ma.wire_exit_z - 1.4),
          new THREE.Vector3(ma.wire_saddle_x, y0, ma.wire_saddle_z),
          new THREE.Vector3(ma.wire_saddle_x - 3.6, cy + ph.dy * 1.28, zEnd + 0.4),
          new THREE.Vector3(ma.wire_end_x + 7.2, yEnd, zEnd),
        ]);
        const wireMesh = new THREE.Mesh(new THREE.TubeGeometry(curve, 24, wireRadius, 10, false), wireMat);
        escLeadsGroup.add(wireMesh);

        const shrink = new THREE.Mesh(shrinkGeo, shrinkMat);
        shrink.rotation.z = Math.PI / 2;
        shrink.position.set(ma.wire_end_x + 5.8, yEnd, zEnd);
        escLeadsGroup.add(shrink);

        const bullet = new THREE.Mesh(bulletGeo, goldMat);
        bullet.rotation.z = Math.PI / 2;
        bullet.position.set(ma.wire_end_x + 1.4, yEnd, zEnd);
        escLeadsGroup.add(bullet);

        const tip = new THREE.Mesh(tipGeo, goldMat);
        tip.position.set(ma.wire_end_x - 1.6, yEnd, zEnd);
        escLeadsGroup.add(tip);
      }

      const rotRecs = records.filter(
        (r) => r.item.assembly === asmId && rotorTokens.some((tok) => r.item.name.includes(tok))
      );

      rigs.push({
        asmId,
        ma,
        asmGroup,
        botMagRing,
        topMagRing,
        escLeadsGroup,
        rotRecs,
        allMats,
        nickelMat,
        spinAngle: 0,
        spinSpeed: asmId === "af6212" ? 3.8 : 5.4,
      });
      resolve();
    }, undefined, (err) => reject(new Error(`Failed to load ${ma.magnet_stl}: ${err}`)));
  })));

  const zAxis = new THREE.Vector3(0, 0, 1);
  const zSpinQ = new THREE.Quaternion();

  function applySpin(rig) {
    rig.botMagRing.rotation.z = rig.spinAngle;
    rig.topMagRing.rotation.z = rig.spinAngle;
    zSpinQ.setFromAxisAngle(zAxis, rig.spinAngle);
    for (const rec of rig.rotRecs) {
      rec.mesh.quaternion.copy(zSpinQ).multiply(rec.baseQuat);
    }
  }

  function updateLook() {
    for (const rig of rigs) {
      const ma = rig.ma;
      const asmVisible = (state.assembly === "all" || state.assembly === rig.asmId) && !state.isolated;
      rig.asmGroup.visible = asmVisible;

      const eb = ma.explode_mag_bot || [0, 0, 0];
      const et = ma.explode_mag_top || [0, 0, 0];
      rig.botMagRing.position.set(
        ma.center_xy[0] + eb[0] * state.explode,
        ma.center_xy[1] + eb[1] * state.explode,
        ma.z_mag_bot + eb[2] * state.explode
      );
      rig.topMagRing.position.set(
        ma.center_xy[0] + et[0] * state.explode,
        ma.center_xy[1] + et[1] * state.explode,
        ma.z_mag_top + et[2] * state.explode
      );
      rig.escLeadsGroup.visible = asmVisible;

      if (state.colorMode === "Material") {
        rig.nickelMat.color.set("#93c5fd");
      } else if (state.colorMode === "Mass") {
        rig.nickelMat.color.set("#38bdf8");
      } else {
        rig.nickelMat.color.set("#dbeafe");
      }

      const planes = state.section === "none" ? [] : [clipPlane];
      for (const m of rig.allMats) {
        m.transparent = state.xray;
        m.opacity = state.xray ? 0.32 : 1.0;
        m.depthWrite = !state.xray;
        m.clippingPlanes = planes;
        m.needsUpdate = true;
      }
    }
  }

  function updateSpin(dt) {
    if (!state.spinMotors) return;
    for (const rig of rigs) {
      rig.spinAngle = (rig.spinAngle + dt * rig.spinSpeed) % (Math.PI * 2);
      applySpin(rig);
    }
  }

  function resetSpin() {
    for (const rig of rigs) {
      rig.spinAngle = 0;
      applySpin(rig);
    }
  }

  function getBoundsObjects(asmFilter) {
    return rigs
      .filter((r) => r.asmGroup.visible && (asmFilter === "all" || r.asmId === asmFilter))
      .map((r) => r.asmGroup);
  }

  return { updateLook, updateSpin, resetSpin, getBoundsObjects };
}

// ---------------------------------------------------------------------------
// Live 3D 1-Motor Geared & Axial-Cam Auto-Traversing Multi-Bay Winder Engine
//   - 1 single Yellow TT motor drives all +Y bays AND 2-stage axial-cam traverse
//   - Bay k (k = 0,1,2...) at Y = k * 48 mm spins in alternating direction +/-1
// ---------------------------------------------------------------------------
function createWinder3D() {
  const wc = manifest.winder_coords || {};
  const wo = manifest.winder_origin || [75, 0, 0];
  const OX = wo[0] ?? 75;
  const BAY_PITCH = wc.bay_pitch_mm ?? 48;
  const SPINDLE_Z = wc.spindle_z ?? 48;
  const Y_L1 = wc.y_l1 ?? -45;
  const Y_C2 = wc.y_c2 ?? -87;
  const WIND_X = OX + (wc.x_wind ?? 69);
  const ENCODER_X = OX + (wc.x_encoder ?? 93);
  const GANG_BAR_Z = wc.gang_bar_z ?? 88;
  const NOZZLE_TOP_Z = wc.nozzle_top_z ?? 97;
  const NOZZLE_TIP_Z = wc.nozzle_tip_z ?? 64.0;
  const SPOOL_X = OX + 141;
  const SPOOL_Z = 86.0;

  const dynGroup = new THREE.Group();
  dynGroup.name = "winder-dynamic-3d";
  scene.add(dynGroup);

  const steelMat = new THREE.MeshStandardMaterial({ color: 0xb8c4d4, metalness: 0.85, roughness: 0.25 });
  const copperMat = new THREE.MeshStandardMaterial({ color: 0xd97724, metalness: 0.85, roughness: 0.24, emissive: 0x260c00 });
  const wireLiveMat = new THREE.MeshStandardMaterial({ color: 0xffa040, metalness: 0.65, roughness: 0.2, emissive: 0x6b2800 });
  const spoolFlangeMat = new THREE.MeshStandardMaterial({ color: 0x1e2631, metalness: 0.15, roughness: 0.65 });
  const ledOffMat = new THREE.MeshStandardMaterial({ color: 0x1e3a28, emissive: 0x062010, roughness: 0.4 });
  const ledCyanMat = new THREE.MeshStandardMaterial({ color: 0x38bdf8, emissive: 0x0284c7, roughness: 0.2 });

  // Single 20-slot Optical Encoder LED on Bay #1 tailstock
  const ledEnc = new THREE.Mesh(new THREE.SphereGeometry(2.6, 12, 10), ledCyanMat);
  ledEnc.position.set(ENCODER_X, 16, SPINDLE_Z + 8);
  dynGroup.add(ledEnc);

  function wrapRec(name) {
    const r = byName.get(name);
    if (!r) return null;
    return {
      mesh: r.mesh,
      basePos: r.basePos.clone(),
      baseQuat: new THREE.Quaternion().setFromEuler(r.baseRot),
    };
  }

  const wrapPinionTT = wrapRec("winder_gear_tt_16t");
  const wrapRed1_12t = wrapRec("winder_gear_red1_12t");
  const wrapClusterL1 = wrapRec("winder_gear_cluster_l1");
  const wrapCamGearC2 = wrapRec("winder_cam_gear_c2");
  const wrapShaftL1 = wrapRec("winder_shaft_l1");
  const wrapShaftC2 = wrapRec("winder_shaft_c2");
  const wrapCarriage = wrapRec("winder_cam_carriage");
  const wrapGangMaster = wrapRec("winder_gang_bar_master");

  // Cloned templates for dynamic 3+ geared motorless bays
  const tplBay = byName.get("winder_addon_bay_2");
  const tplGear24Even = byName.get("winder_gear_bay_1");
  const tplGear24Odd = byName.get("winder_gear_bay_2");
  const tplManL = byName.get("winder_mandrel_vtol_l");
  const tplManR = byName.get("winder_mandrel_vtol_r");
  const tplGang = byName.get("winder_gang_bar_2");
  const tplNoz = byName.get("winder_nozzle_2") || byName.get("winder_nozzle_1");
  const tplSpool = byName.get("winder_spool_2") || byName.get("winder_spool_1");
  const tplShaft = byName.get("winder_shaft_bay_2");
  const wrapEncoder1 = wrapRec("winder_encoder_1");

  const armRigs = [];

  function cloneRecordMesh(rec, x, y, z, parent) {
    if (!rec) return null;
    const mesh = new THREE.Mesh(rec.mesh.geometry, rec.mesh.material.clone());
    mesh.position.set(x, y, z);
    mesh.rotation.copy(rec.baseRot);
    parent.add(mesh);
    return { mesh, basePos: new THREE.Vector3(x, y, z), baseQuat: new THREE.Quaternion().setFromEuler(rec.baseRot) };
  }

  function makeCopperSpool(ySpindle) {
    const g = new THREE.Group();
    g.position.set(SPOOL_X, ySpindle, SPOOL_Z);
    const fGeo = new THREE.CylinderGeometry(16, 16, 2.0, 28);
    const f1 = new THREE.Mesh(fGeo, spoolFlangeMat);
    f1.position.y = -9;
    const f2 = f1.clone();
    f2.position.y = 9;
    const core = new THREE.Mesh(new THREE.CylinderGeometry(13.5, 13.5, 16, 28), copperMat);
    const marker = new THREE.Mesh(new THREE.BoxGeometry(34, 2.4, 1.4), steelMat);
    marker.position.y = 10.2;
    g.add(f1, f2, core, marker);
    return g;
  }

  function makeWireSegment() {
    return new THREE.Mesh(new THREE.CylinderGeometry(0.6, 0.6, 1, 8), wireLiveMat);
  }

  function positionCylinderBetween(mesh, pA, pB) {
    const dir = new THREE.Vector3().subVectors(pB, pA);
    const len = dir.length();
    if (len < 0.01) { mesh.visible = false; return; }
    mesh.visible = true;
    mesh.position.copy(pA).addScaledVector(dir, 0.5);
    mesh.scale.set(1, len, 1);
    mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize());
  }

  function ensureArmRig(idx) {
    if (armRigs[idx]) return armRigs[idx];
    const yBay = idx * BAY_PITCH;
    const rigGroup = new THREE.Group();
    dynGroup.add(rigGroup);

    let gearWrap, manLWrap, manRWrap, gangWrap, nozWrap, shaftWrap;
    if (idx === 0) {
      gearWrap = wrapRec("winder_gear_bay_1");
      manLWrap = wrapRec("winder_mandrel_vtol_l");
      manRWrap = wrapRec("winder_mandrel_vtol_r");
      gangWrap = null; // Bay #1 nozzle rides on wrapGangMaster
      nozWrap = wrapRec("winder_nozzle_1");
      shaftWrap = wrapRec("winder_shaft_bay_1");
    } else if (idx === 1) {
      gearWrap = wrapRec("winder_gear_bay_2");
      manLWrap = wrapRec("winder_mandrel_quad_l");
      manRWrap = wrapRec("winder_mandrel_quad_r");
      gangWrap = wrapRec("winder_gang_bar_2");
      nozWrap = wrapRec("winder_nozzle_2");
      shaftWrap = wrapRec("winder_shaft_bay_2");
    } else {
      cloneRecordMesh(tplBay, OX, yBay, 0, rigGroup);
      gearWrap = cloneRecordMesh(idx % 2 === 1 ? tplGear24Odd : tplGear24Even, OX + 5.0, yBay, SPINDLE_Z, rigGroup);
      manLWrap = cloneRecordMesh(tplManL, OX + 63.4, yBay, SPINDLE_Z, rigGroup);
      manRWrap = cloneRecordMesh(tplManR, OX + 72.1, yBay, SPINDLE_Z, rigGroup);
      gangWrap = cloneRecordMesh(tplGang, WIND_X, yBay, GANG_BAR_Z, rigGroup);
      nozWrap = cloneRecordMesh(tplNoz, WIND_X, yBay, NOZZLE_TOP_Z, rigGroup);
      shaftWrap = cloneRecordMesh(tplShaft, OX + 2.0, yBay, SPINDLE_Z - 2.6, rigGroup);
      cloneRecordMesh(tplSpool, OX + 135, yBay, 0, rigGroup);
    }

    // Dynamic 3D copper coil loops around X-axis centered at (WIND_X, yBay, SPINDLE_Z)
    const coilGroup = new THREE.Group();
    coilGroup.position.set(WIND_X, yBay, SPINDLE_Z);
    rigGroup.add(coilGroup);

    const isQuad = idx === 1;
    const baseCoilRadius = isQuad ? 6.2 : 8.2;
    const turnRings = [];
    for (let t = 0; t < 48; t++) {
      const ring = new THREE.Mesh(new THREE.TorusGeometry(baseCoilRadius, 0.65, 8, 28), copperMat);
      ring.rotation.y = Math.PI / 2;
      ring.scale.set(1.12, 0.92, 1.0);
      ring.visible = false;
      coilGroup.add(ring);
      turnRings.push(ring);
    }

    const spool = makeCopperSpool(yBay);
    rigGroup.add(spool);

    const wireSpoolToNoz = makeWireSegment();
    const wireNozToBobbin = makeWireSegment();
    rigGroup.add(wireSpoolToNoz, wireNozToBobbin);

    const contactDot = new THREE.Mesh(new THREE.SphereGeometry(1.4, 10, 8), wireLiveMat);
    contactDot.visible = false;
    rigGroup.add(contactDot);

    const rig = {
      idx, yBay, baseCoilRadius, rigGroup,
      gearWrap, manLWrap, manRWrap, gangWrap, nozWrap, shaftWrap,
      coilGroup, turnRings, spool, wireSpoolToNoz, wireNozToBobbin, contactDot,
    };
    armRigs[idx] = rig;
    return rig;
  }

  ensureArmRig(0);
  ensureArmRig(1);

  let latestSim = {
    state: "IDLE",
    turns: 0,
    targetTurns: 10,
    layer: 1,
    turnsPerLayer: 5,
    camRatio: 10,
    travNorm: -0.5,
    travMm: 0,
    bobbinWidthMm: 6.2,
    travDir: 1,
    rpm: 0,
    arms: [
      { id: 0, label: "Bay #1", turns: 0, target: 10, done: false },
      { id: 1, label: "Bay #2", turns: 0, target: 10, done: false },
    ],
    activeTab: false,
  };

  function updateHud(sim) {
    const hud = $("sim-hud");
    if (!hud) return;
    const show = sim.activeTab || sim.state === "RUNNING" || sim.state === "WINDING" || sim.state === "DONE" || sim.state === "PAUSED";
    hud.hidden = !show;
    if (!show) return;
    const dirLabel = sim.travDir >= 0 ? "L → R" : "R ← L";
    const statusCls = sim.state === "DONE" ? "ok" : "mode";
    hud.innerHTML =
      `<div class="${statusCls}">1-MOTOR GEARED WINDER · ${sim.state}</div>` +
      `<div><b>Turns:</b> ${sim.turns.toFixed(1)} / ${sim.targetTurns} &nbsp; <b>Layer:</b> ${sim.layer}</div>` +
      `<div><b>Cam Stroke:</b> ${sim.travMm.toFixed(2)} / ${sim.bobbinWidthMm.toFixed(1)} mm (${dirLabel})</div>` +
      `<div class="muted"><b>Geared Y-Bays:</b> ${sim.arms.length} (1 TT Motor) &nbsp; <b>Spindle:</b> ${Math.round(sim.rpm)} RPM</div>`;
  }

  const xAxis = new THREE.Vector3(1, 0, 0);
  const tmpSpinQ = new THREE.Quaternion();

  function spinWrapAroundX(wrap, angleRad) {
    if (!wrap) return;
    tmpSpinQ.setFromAxisAngle(xAxis, angleRad);
    wrap.mesh.quaternion.copy(tmpSpinQ).multiply(wrap.baseQuat);
  }

  function spinBedShaftAroundX(wrap, angleRad) {
    if (!wrap) return;
    // Printed PETG D-shaft STL sits on z=0..5.2 with axis at local (y=0, z=+2.6)
    const offsetZ = SPINDLE_Z - wrap.basePos.z; // +2.6 mm
    wrap.mesh.position.y = wrap.basePos.y + offsetZ * Math.sin(angleRad);
    wrap.mesh.position.z = SPINDLE_Z - offsetZ * Math.cos(angleRad);
    tmpSpinQ.setFromAxisAngle(xAxis, angleRad);
    wrap.mesh.quaternion.copy(tmpSpinQ).multiply(wrap.baseQuat);
  }

  function applyPose(sim) {
    latestSim = { ...latestSim, ...sim };
    const showWinder = state.assembly === "all" || state.assembly === "winder";
    dynGroup.visible = showWinder && state.explode === 0 && !state.isolated;

    const numArms = Math.max(1, (latestSim.arms || []).length);
    for (let i = 0; i < numArms; i++) ensureArmRig(i);
    for (let i = 0; i < armRigs.length; i++) {
      if (armRigs[i]) armRigs[i].rigGroup.visible = dynGroup.visible && i < numArms;
    }

    const strokeMm = Math.max(3.5, Math.min(8.0, Number(latestSim.bobbinWidthMm) || 6.2));
    const travOffsetX = (latestSim.travNorm || 0) * strokeMm;
    const baseSpinAngle = (latestSim.turns || 0) * Math.PI * 2;
    const camRatio = Math.max(2, Number(latestSim.camRatio) || 10);

    if (state.explode === 0) {
      // 1. Exact zero-interference meshing gear & printed PETG shaft rotations around X!
      spinWrapAroundX(wrapPinionTT, -1.5 * baseSpinAngle);
      spinWrapAroundX(wrapRed1_12t, baseSpinAngle);
      spinWrapAroundX(wrapClusterL1, -0.25 * baseSpinAngle);
      spinBedShaftAroundX(wrapShaftL1, -0.25 * baseSpinAngle);
      spinWrapAroundX(wrapCamGearC2, (1.0 / camRatio) * baseSpinAngle);
      spinBedShaftAroundX(wrapShaftC2, (1.0 / camRatio) * baseSpinAngle);
      spinWrapAroundX(wrapEncoder1, baseSpinAngle);

      // 2. Slide Dovetail Cam Follower Carriage + Master Gang Bar along X via V-groove cam!
      if (wrapCarriage) wrapCarriage.mesh.position.x = wrapCarriage.basePos.x + travOffsetX;
      if (wrapGangMaster) wrapGangMaster.mesh.position.x = wrapGangMaster.basePos.x + travOffsetX;
    } else {
      // Restore base orientation when user operates Explode slider
      spinBedShaftAroundX(wrapShaftL1, 0);
      spinBedShaftAroundX(wrapShaftC2, 0);
      if (wrapShaftL1) wrapShaftL1.mesh.position.copy(wrapShaftL1.basePos).addScaledVector(byName.get("winder_shaft_l1").explodeVec, state.explode);
      if (wrapShaftC2) wrapShaftC2.mesh.position.copy(wrapShaftC2.basePos).addScaledVector(byName.get("winder_shaft_c2").explodeVec, state.explode);
    }

    const encSlotOn = Math.floor((latestSim.turns || 0) * 40) % 2 === 0;
    ledEnc.material = (latestSim.state === "RUNNING" || latestSim.state === "WINDING") && encSlotOn ? ledCyanMat : ledOffMat;

    // 3. Spin alternating +Y bays (+/-omega), slide modular gang arms + nozzles along X, grow copper coils!
    const tpl = Math.max(1, Math.round(latestSim.turnsPerLayer || 5));
    for (let i = 0; i < numArms; i++) {
      const rig = armRigs[i];
      const armState = latestSim.arms[i] || { turns: latestSim.turns, target: latestSim.targetTurns };
      const armTurns = Number(armState.turns || 0);
      const bayDir = i % 2 === 0 ? 1 : -1;
      const bayAngle = bayDir * armTurns * Math.PI * 2;

      if (state.explode === 0) {
        spinWrapAroundX(rig.gearWrap, bayAngle);
        spinWrapAroundX(rig.manLWrap, bayAngle);
        spinWrapAroundX(rig.manRWrap, bayAngle);
        spinBedShaftAroundX(rig.shaftWrap, bayAngle);
        if (rig.gangWrap) rig.gangWrap.mesh.position.x = rig.gangWrap.basePos.x + travOffsetX;
        if (rig.nozWrap) rig.nozWrap.mesh.position.x = rig.nozWrap.basePos.x + travOffsetX;
      } else if (rig.shaftWrap) {
        spinWrapAroundX(rig.shaftWrap, 0);
      }

      const wholeTurns = Math.min(rig.turnRings.length, Math.floor(armTurns));
      rig.coilGroup.rotation.x = bayAngle;
      const spreadX = rig.idx === 1 ? 3.5 : Math.max(4.6, strokeMm * 0.85);
      for (let t = 0; t < rig.turnRings.length; t++) {
        const ring = rig.turnRings[t];
        if (t < wholeTurns) {
          const layerIdx = Math.floor(t / tpl);
          const posInLayer = t % tpl;
          const frac = tpl <= 1 ? 0.5 : posInLayer / (tpl - 1);
          const norm = layerIdx % 2 === 0 ? (frac - 0.5) : (0.5 - frac);
          const xOffset = norm * spreadX;
          const rScale = 1.0 + layerIdx * 0.14;
          ring.visible = true;
          ring.position.set(xOffset, 0, 0);
          ring.scale.set(1.12 * rScale, 0.92 * rScale, 1.0);
        } else {
          ring.visible = false;
        }
      }

      const nozX = WIND_X + (state.explode === 0 ? travOffsetX : 0);
      const spoolExit = new THREE.Vector3(SPOOL_X - 8, rig.yBay, SPOOL_Z);
      const nozTop = new THREE.Vector3(nozX, rig.yBay, NOZZLE_TOP_Z);
      const nozTip = new THREE.Vector3(nozX, rig.yBay, NOZZLE_TIP_Z);
      const curLayer = Math.max(0, (latestSim.layer || 1) - 1);
      const bobR = rig.baseCoilRadius * (1.0 + curLayer * 0.14);
      const bobX = WIND_X + (latestSim.travNorm || 0) * spreadX;
      const bobContact = new THREE.Vector3(
        bobX,
        rig.yBay + Math.sin(bayAngle) * bobR * 0.22,
        SPINDLE_Z + bobR
      );

      rig.spool.rotation.y = -armTurns * Math.PI * 0.7;
      positionCylinderBetween(rig.wireSpoolToNoz, spoolExit, nozTop);
      positionCylinderBetween(rig.wireNozToBobbin, nozTip, bobContact);
      rig.contactDot.visible = dynGroup.visible && (latestSim.state === "RUNNING" || latestSim.state === "WINDING" || wholeTurns > 0);
      rig.contactDot.position.copy(bobContact);
    }

    updateHud(latestSim);
  }

  function focusWinder() {
    if (state.assembly !== "winder") {
      state.assembly = "winder";
      document.querySelectorAll("#assemblies button").forEach((b) => {
        b.classList.toggle("active", b.textContent === "Coil Winder Jig");
      });
    }
    if (state.explode !== 0) {
      state.explode = 0;
      if ($("explode")) $("explode").value = 0;
      if ($("amount")) $("amount").textContent = "0%";
    }
    applyLook();
    const wIdx = VIEWS.findIndex((v) => v.focus === "winder");
    setView(wIdx >= 0 ? wIdx : 0);
  }

  return {
    update: (sim) => applyPose(sim),
    focusWinder,
    setTabActive: (isActive) => {
      latestSim.activeTab = isActive;
      if (isActive) focusWinder();
      updateHud(latestSim);
    },
    getArmCount: () => (latestSim.arms || []).length,
    getBoundsObjects: () => armRigs.filter((r) => r && r.rigGroup.visible).map((r) => r.rigGroup),
  };
}

function setupKit() {
  kit = initKit({
    project: "drone-motor-lab",
    title: "Drone Motor Lab",
    canvas: renderer.domElement,
    overlay: $("overlay"),
    render: frame,
    tabs: ["model", "parts", "checks", ["winder", "Coil Winder"], "checklist"],
    onTab: (id) => {
      if (winder3D) winder3D.setTabActive(id === "winder");
    },
  });
  window.addEventListener("keydown", (e) => {
    if (e.key === "Escape" && !e.defaultPrevented && state.selected) {
      select(null);
    }
  });
}

function visibleRecords(filterAsm) {
  const asm = filterAsm ?? state.assembly;
  return records.filter((r) => !r.hidden && (asm === "all" || r.item.assembly === asm) && (!state.isolated || r.item.name === state.isolated));
}

function applyLook() {
  const masses = records.map((r) => r.item.mass_g || 0);
  const lo = Math.min(...masses, 0);
  const hi = Math.max(...masses, 1);

  for (const r of records) {
    const visible = !r.hidden && (state.assembly === "all" || r.item.assembly === state.assembly) && (!state.isolated || r.item.name === state.isolated);
    r.mesh.visible = visible;
    r.mesh.position.copy(r.basePos).addScaledVector(r.explodeVec, state.explode);

    const mat = r.mesh.material;
    if (state.colorMode === "Reference") {
      mat.color.set(r.item.color || "#64748b");
    } else if (state.colorMode === "Material") {
      mat.color.set(r.prof?.matColor || (r.item.material === "CF-PETG" ? "#334155" : "#eab308"));
    } else {
      const t = hi === lo ? 0.5 : (r.item.mass_g - lo) / (hi - lo);
      mat.color.setHSL(0.58 - t * 0.56, 0.78, 0.5);
    }

    const isSelected = state.selected === r.item.name;
    mat.emissive.setHex(isSelected ? 0x382010 : 0x000000);
    mat.transparent = state.xray;
    mat.opacity = state.xray ? 0.32 : 1.0;
    mat.depthWrite = !state.xray;
    mat.clippingPlanes = state.section === "none" ? [] : [clipPlane];
    mat.needsUpdate = true;
  }
  if (motors3D) motors3D.updateLook();
  if (winder3D) winder3D.update({});
}

function setSection(val) {
  state.section = val;
  if (val === "y0") clipPlane.set(new THREE.Vector3(0, 1, 0), 0);
  else if (val === "x0") clipPlane.set(new THREE.Vector3(1, 0, 0), 0);
  else if (val === "z20") clipPlane.set(new THREE.Vector3(0, 0, -1), 20);
  if ($("section-sel")) $("section-sel").value = val;
  applyLook();
}

function setLabels(on) {
  state.labels = !!on;
  if ($("labels")) $("labels").checked = state.labels;
  const ql = $("quick-labels");
  if (ql) {
    ql.textContent = `Labels: ${state.labels ? "ON" : "OFF"}`;
    ql.classList.toggle("active", state.labels);
  }
  frame();
}

function setView(idx) {
  state.view = ((idx % VIEWS.length) + VIEWS.length) % VIEWS.length;
  const v = VIEWS[state.view];
  const focusAsm = v.focus || state.assembly;
  const box = new THREE.Box3();
  const targetRecs = visibleRecords(focusAsm);
  (targetRecs.length ? targetRecs : records).forEach((r) => box.expandByObject(r.mesh));
  if (motors3D && (focusAsm === "all" || focusAsm === "af6212" || focusAsm === "af4408")) {
    motors3D.getBoundsObjects(focusAsm).forEach((g) => box.expandByObject(g));
  }
  if (winder3D && (v.focus === "winder" || state.assembly === "winder")) {
    winder3D.getBoundsObjects().forEach((g) => box.expandByObject(g));
  }
  const center = new THREE.Vector3();
  const size = new THREE.Vector3();
  box.getCenter(center);
  box.getSize(size);
  const radius = Math.max(45, size.length() * 0.5);
  const dir = new THREE.Vector3(...v.dir).normalize();
  const isMotorFocus = focusAsm === "af6212" || focusAsm === "af4408";
  const distMul = isMotorFocus && state.explode > 0.05 ? Math.max(v.distMul || 2.35, 2.65) : (v.distMul || 1.55);
  camera.position.copy(center).addScaledVector(dir, radius * distMul);
  controls.target.copy(center);
  controls.update();

  if ($("view-label")) $("view-label").textContent = v.name;
  document.querySelectorAll("#views button").forEach((b, i) => b.classList.toggle("active", i === state.view));
  frame();
}

function select(name) {
  state.selected = name;
  document.querySelectorAll("#part-list .item-btn").forEach((b) => b.classList.toggle("active", b.dataset.name === name));
  if (!name) {
    kit.inspector(null);
    applyLook();
    frame();
    return;
  }
  const rec = byName.get(name);
  if (!rec) return;
  const item = rec.item;
  kit.inspector({
    name: item.label,
    sub: item.name,
    pill: [item.material, item.material === "CF-PETG" ? "info" : "hold"],
    rows: [
      ["Assembly", item.group],
      ["Material", item.material],
      ["Mass", `${item.mass_g.toFixed(1)} g`],
      ["Volume", `${Number(item.volume_cm3).toFixed(2)} cm³`],
      ["Triangles", String(item.triangles)],
    ],
    note: item.note,
    isolated: state.isolated === name,
    canHide: true,
    downloads: item.download ? [["STL to print", item.download]] : [],
    onAction: (act) => {
      if (act === "close") select(null);
      else if (act === "hide") { rec.hidden = true; select(null); buildPartList(); }
      else if (act === "isolate") { state.isolated = state.isolated === name ? null : name; select(name); }
    },
  });
  applyLook();
  frame();
}

function wireModelTab() {
  const asmEl = $("assemblies");
  (manifest.assemblies || [{ id: "all", label: "All (Bench)" }]).forEach((a) => {
    const b = document.createElement("button");
    b.textContent = a.label;
    b.classList.toggle("active", a.id === state.assembly);
    b.onclick = () => {
      state.assembly = a.id;
      asmEl.querySelectorAll("button").forEach((x) => x.classList.toggle("active", x === b));
      applyLook();
      setView(state.view);
    };
    asmEl.appendChild(b);
  });

  const viewsEl = $("views");
  VIEWS.forEach((v, i) => {
    const b = document.createElement("button");
    b.textContent = v.name;
    b.classList.toggle("active", i === 0);
    b.onclick = () => setView(i);
    viewsEl.appendChild(b);
  });

  const colorsEl = $("colors");
  ["Reference", "Material", "Mass"].forEach((mode) => {
    const b = document.createElement("button");
    b.textContent = mode;
    b.classList.toggle("active", mode === state.colorMode);
    b.onclick = () => {
      state.colorMode = mode;
      colorsEl.querySelectorAll("button").forEach((x) => x.classList.toggle("active", x === b));
      applyLook();
    };
    colorsEl.appendChild(b);
  });

  $("explode").oninput = (e) => {
    state.explode = Number(e.target.value) / 100;
    $("amount").textContent = `${e.target.value}%`;
    applyLook();
  };
  $("section-sel").onchange = (e) => setSection(e.target.value);
  $("labels").onchange = (e) => setLabels(e.target.checked);
  $("quick-labels").onclick = () => setLabels(!state.labels);
  $("xray").onchange = (e) => { state.xray = e.target.checked; applyLook(); };
  $("spin").onchange = (e) => { state.spin = e.target.checked; controls.autoRotate = state.spin; };
  if ($("spin-motors")) {
    $("spin-motors").onchange = (e) => { state.spinMotors = e.target.checked; };
  }
  $("show-all-btn").onchange = (e) => {
    if (e.target.checked) {
      records.forEach((r) => { r.hidden = false; });
      state.isolated = null;
    }
    applyLook();
    buildPartList();
  };
  $("reset").onclick = () => {
    state.assembly = "all";
    document.querySelectorAll("#assemblies button").forEach((b, i) => b.classList.toggle("active", i === 0));
    state.explode = 0; $("explode").value = 0; $("amount").textContent = "0%";
    state.xray = false; $("xray").checked = false;
    state.spin = false; $("spin").checked = false; controls.autoRotate = false;
    state.spinMotors = false; if ($("spin-motors")) $("spin-motors").checked = false;
    if (motors3D) motors3D.resetSpin();
    state.isolated = null;
    records.forEach((r) => { r.hidden = false; });
    $("show-all-btn").checked = true;
    setSection("none");
    select(null);
    buildPartList();
    setView(0);
  };
}

let partFilter = "All";
function buildPartList() {
  const list = $("part-list");
  if (!list) return;
  const q = ($("filter")?.value || "").trim().toLowerCase();
  list.innerHTML = "";
  let count = 0;
  for (const r of records) {
    const it = r.item;
    if (partFilter !== "All" && it.group !== partFilter && it.material !== partFilter) continue;
    if (q && !`${it.name} ${it.label} ${it.material} ${it.group} ${it.note}`.toLowerCase().includes(q)) continue;
    count += 1;
    const b = document.createElement("button");
    b.className = "item-btn" + (it.name === state.selected ? " active" : "") + (r.hidden ? " dim" : "");
    b.dataset.name = it.name;
    b.innerHTML = `<span><b>${it.label}</b><br><small class="muted">${it.group} · ${it.mass_g.toFixed(1)} g</small></span><span class="pill info">${it.material}</span>`;
    b.onclick = () => select(it.name);
    list.appendChild(b);
  }
  if ($("part-count")) $("part-count").textContent = String(count);
}

function wirePartsTab() {
  const pills = $("part-filters");
  ["All", "AF-6212-VTOL (9N12P)", "AF-4408-QUAD (9N12P)", "1-Motor Geared Winder", "CF-PETG", "PETG"].forEach((f) => {
    const b = document.createElement("button");
    b.className = "pill-btn" + (f === partFilter ? " active" : "");
    b.textContent = f;
    b.onclick = () => {
      partFilter = f;
      pills.querySelectorAll("button").forEach((x) => x.classList.toggle("active", x === b));
      buildPartList();
    };
    pills.appendChild(b);
  });
  $("filter").oninput = buildPartList;
  buildPartList();
}

function wireChecksTab() {
  const dl = $("headline-dl");
  if (dl) {
    dl.innerHTML = (manifest.headline || []).map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join("");
  }
  const checks = manifest.checks || [];
  const passed = checks.filter((c) => c.pass).length;
  if ($("gate-summary")) {
    $("gate-summary").innerHTML = `<span class="pill pass">${passed}/${checks.length} passed</span>`;
  }
  if ($("gate-list")) {
    $("gate-list").innerHTML = checks.map((c) =>
      `<div class="item-btn"><span><b>${c.title}</b><small class="muted">${c.detail}</small></span><span class="pill ${c.pass ? "pass" : "hold"}">${c.pass ? "PASS" : "CHECK"}</span></div>`
    ).join("");
  }
  kit.setTabBadge("checks", `${passed}/${checks.length}`);
}

function wireChecklistTab() {
  const list = $("checklist-list");
  if (!list) return;
  const key = "drone-motor-lab-checklist-v1";
  let saved = {};
  try { saved = JSON.parse(localStorage.getItem(key) || "{}"); } catch {}

  const phases = manifest.checklist || [];
  let html = "";
  for (const ph of phases) {
    html += `<h3>${ph.phase}</h3>`;
    for (const it of ph.items || []) {
      html += `<label class="chk-row"><input type="checkbox" data-id="${it.id}" ${saved[it.id] ? "checked" : ""} /> <span>${it.label || it.text || ""}</span></label>`;
    }
  }
  list.innerHTML = html;

  const update = () => {
    const boxes = [...list.querySelectorAll("input[type=checkbox]")];
    const done = boxes.filter((b) => b.checked).length;
    if ($("chk-count")) $("chk-count").textContent = `${done} / ${boxes.length} done`;
    if ($("chk-progress-bar")) $("chk-progress-bar").style.width = boxes.length ? `${(done / boxes.length) * 100}%` : "0%";
    kit.setTabBadge("checklist", `${done}/${boxes.length}`);
  };
  list.onchange = () => {
    saved = {};
    list.querySelectorAll("input[type=checkbox]").forEach((b) => { saved[b.dataset.id] = b.checked; });
    try { localStorage.setItem(key, JSON.stringify(saved)); } catch {}
    update();
  };
  if ($("chk-copy")) $("chk-copy").onclick = () => {
    const lines = [];
    for (const ph of phases) {
      lines.push(`## ${ph.phase}`);
      for (const it of ph.items || []) lines.push(`- [${saved[it.id] ? "x" : " "}] ${it.text}`);
    }
    const text = lines.join("\n");
    if ($("chk-copy-box") && $("chk-copy-text")) {
      $("chk-copy-text").value = text;
      $("chk-copy-box").hidden = false;
    }
    navigator.clipboard?.writeText(text).catch(() => {});
  };
  if ($("chk-reset")) $("chk-reset").onclick = () => {
    saved = {};
    try { localStorage.removeItem(key); } catch {}
    list.querySelectorAll("input[type=checkbox]").forEach((b) => { b.checked = false; });
    update();
  };
  update();
}

function setupCallouts() {
  const layer = $("callout-layer");
  if (!layer) return;
  layer.innerHTML = "";
  callouts.length = 0;
  for (const c of manifest.callouts || []) {
    const rec = byName.get(c.part);
    if (!rec) continue;
    const el = document.createElement("div");
    el.className = "callout-pill";
    el.dataset.part = c.part;
    el.innerHTML = `<span>${c.text}</span><span class="x-btn" title="Hide this label">×</span>`;
    el.onclick = (e) => {
      if (e.target.classList.contains("x-btn")) {
        c._dismissed = true;
        el.style.display = "none";
        frame();
        return;
      }
      select(c.part);
    };
    layer.appendChild(el);
    callouts.push({ def: c, rec, el });
  }
}

function updateCallouts() {
  const overlay = $("overlay");
  if (!overlay) return;
  const rect = renderer.domElement.getBoundingClientRect();
  const rw = Math.max(1, Math.round(rect.width));
  const rh = Math.max(1, Math.round(rect.height));
  if (overlay.width !== rw || overlay.height !== rh) {
    overlay.width = rw;
    overlay.height = rh;
  }
  const ctx = overlay.getContext("2d");
  if (ctx) ctx.clearRect(0, 0, rw, rh);
  if (!state.labels) {
    for (const c of callouts) c.el.style.display = "none";
    return;
  }

  const items = [];
  const box = new THREE.Box3();
  const center = new THREE.Vector3();
  for (const c of callouts) {
    if (c.def._dismissed || !c.rec.mesh.visible) {
      c.el.style.display = "none";
      continue;
    }
    box.setFromObject(c.rec.mesh);
    box.getCenter(center);
    center.project(camera);
    if (center.z >= 1) {
      c.el.style.display = "none";
      continue;
    }
    const ax = (center.x * 0.5 + 0.5) * rw;
    const ay = (-center.y * 0.5 + 0.5) * rh;
    c.el.style.display = "";
    items.push({ el: c.el, x: ax, y: ay - 32, ax, ay, part: c.def.part });
  }

  spreadLabels(items, { x0: 14, y0: 66, x1: rw - 14, y1: rh - 44 }, 6);

  for (const it of items) {
    it.el.style.left = `${it.x}px`;
    it.el.style.top = `${it.y}px`;
    it.el.style.transform = "translate(-50%, -50%)";
    it.el.classList.toggle("active", state.selected === it.part);
  }

  if (ctx) {
    ctx.strokeStyle = "rgba(240, 77, 16, 0.8)";
    ctx.fillStyle = "#f04d10";
    ctx.lineWidth = 1.25;
    for (const it of items) {
      const edge = it.x + (it.ax < it.x ? -1 : 1) * (it.w / 2);
      ctx.beginPath();
      ctx.moveTo(it.ax, it.ay);
      ctx.lineTo(edge, it.y);
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(it.ax, it.ay, 2.5, 0, Math.PI * 2);
      ctx.fill();
    }
  }
}

function frame() {
  if (!renderer || !scene || !camera) return;
  controls.update();
  renderer.render(scene, camera);
  updateCallouts();
}

let lastFrameTime = performance.now();
function animate() {
  requestAnimationFrame(animate);
  const now = performance.now();
  const dt = Math.min(0.1, (now - lastFrameTime) / 1000);
  lastFrameTime = now;
  if (motors3D) motors3D.updateSpin(dt);
  frame();
}

boot();
