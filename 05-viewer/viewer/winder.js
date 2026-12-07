// 05-viewer/viewer/winder.js — Coil Winder tab controller wired to live 3D winder animation + Web Serial
export function initWinder(manifest, winder3D) {
  const $ = (id) => document.getElementById(id);

  const defaults = {
    "AF-6212-VTOL": { turns: 10, wire: 1.2192, width: 6.2, spwm: 190, camRatio: 10 },
    "AF-4408-QUAD": { turns: 12, wire: 0.6096, width: 4.0, spwm: 185, camRatio: 12 },
    "Custom":       { turns: 20, wire: 0.6096, width: 6.2, spwm: 180, camRatio: 10 },
  };
  const motorDefaults = { ...defaults };
  if (manifest && manifest.motors) {
    for (const [k, v] of Object.entries(manifest.motors)) {
      const p = v && v.winding_jig_preset;
      if (p) {
        motorDefaults[k] = {
          turns: p.target_turns || 10,
          wire: p.effective_pitch_mm || p.wire_od_mm || 0.6096,
          width: p.bobbin_width_mm || 6.2,
          spwm: k === "AF-4408-QUAD" ? 185 : 190,
          camRatio: p.cam_gear_ratio || (k === "AF-4408-QUAD" ? 12 : 10),
        };
      }
    }
  }

  let port = null, reader = null, simMode = true, running = false;
  let simTimer = null, simFrame = 0;
  let simStateLabel = "IDLE";
  let cfg = { turns: 10, wire: 1.2192, width: 6.2, spwm: 190, camRatio: 10, slots: 20 };
  let arms = [];
  let telemetry = {
    turns: 0,
    layer: 1,
    travMm: 0,
    travDir: 1,
    rpm: 0,
    done: false,
  };

  const elState = $("w-state");
  const elModeBadge = $("w-mode-badge");
  const elProg = $("w-prog-bar");
  const elTelem = $("w-telemetry");
  const elCanvas = $("w-canvas");
  const elConsole = $("w-console");
  const elArmsList = $("w-arms-list");
  const elArmMode = $("w-arm-mode");
  const elSimSpeed = $("w-sim-speed");
  const elInputs = {
    turns: $("w-turns"),
    wire: $("w-wire"),
    width: $("w-width"),
    spwm: $("w-spwm"),
    camRatio: $("w-cam-ratio"),
    slots: $("w-slots"),
  };

  function log(msg) {
    if (!elConsole) return;
    const line = `[${new Date().toLocaleTimeString()}] ${msg}\n`;
    if ("value" in elConsole && elConsole.tagName === "TEXTAREA") elConsole.value += line;
    else elConsole.textContent += line;
    elConsole.scrollTop = elConsole.scrollHeight;
  }

  function setState(s) {
    simStateLabel = s;
    if (elState) {
      elState.textContent = s;
      elState.className = "badge badge-" + s.toLowerCase();
    }
    if (elModeBadge) {
      elModeBadge.textContent = simMode ? "Simulator" : "Arduino USB";
    }
  }

  function readInputs() {
    for (const k of Object.keys(elInputs)) {
      const el = elInputs[k];
      if (el && el.value !== "") {
        const val = parseFloat(el.value);
        if (!Number.isNaN(val) && val > 0) cfg[k] = val;
      }
    }
  }

  function turnsPerLayer() {
    return Math.max(1, Math.round((cfg.camRatio || 10) * 0.5));
  }

  function sync3D() {
    if (!winder3D) return;
    const tpl = turnsPerLayer();
    const travNorm = cfg.width > 0 ? Math.max(-0.5, Math.min(0.5, telemetry.travMm / cfg.width - 0.5)) : -0.5;
    winder3D.update({
      state: simStateLabel,
      turns: telemetry.turns,
      targetTurns: cfg.turns,
      layer: telemetry.layer,
      turnsPerLayer: tpl,
      camRatio: cfg.camRatio || 10,
      travNorm,
      travMm: telemetry.travMm,
      bobbinWidthMm: cfg.width,
      travDir: telemetry.travDir,
      rpm: telemetry.rpm,
      arms: arms.map((a, i) => ({
        id: i,
        label: a.label,
        mode: a.mode,
        turns: a.turns,
        target: cfg.turns,
        done: a.done,
      })),
    });
  }

  function updateTelemetryUI() {
    const pct = cfg.turns > 0 ? Math.min(100, (telemetry.turns / cfg.turns) * 100) : 0;
    if (elProg) elProg.style.width = `${pct.toFixed(1)}%`;
    if (elTelem) {
      const dirTxt = telemetry.travDir >= 0 ? "L → R" : "R ← L";
      elTelem.textContent =
        `Layer: ${telemetry.layer} | Turns: ${telemetry.turns.toFixed(1)}/${cfg.turns} | Trav: ${telemetry.travMm.toFixed(1)} mm (${dirTxt})`;
    }
    drawSim2D();
    sync3D();
  }

  function send(cmd) {
    if (!simMode && port && port.writable) {
      const line = JSON.stringify(cmd) + "\n";
      const writer = port.writable.getWriter();
      writer.write(new TextEncoder().encode(line)).finally(() => writer.releaseLock());
      log("→ " + line.trim());
    } else if (simMode) {
      handleSimCmd(cmd);
    }
  }

  // --- Presets ---
  function renderPresets() {
    const cont = $("w-presets");
    if (!cont) return;
    cont.innerHTML = "";
    for (const name of Object.keys(motorDefaults)) {
      const btn = document.createElement("button");
      btn.textContent = name;
      btn.className = "btn btn-sm";
      btn.onclick = () => {
        const d = motorDefaults[name];
        if (elInputs.turns) elInputs.turns.value = d.turns;
        if (elInputs.wire) elInputs.wire.value = d.wire;
        if (elInputs.width) elInputs.width.value = d.width;
        if (elInputs.spwm) elInputs.spwm.value = d.spwm;
        if (elInputs.camRatio) elInputs.camRatio.value = d.camRatio;
        readInputs();
        resetRunState();
        log(`Preset loaded: ${name} (${d.turns} turns, ${d.camRatio}:1 cam ratio)`);
      };
      cont.appendChild(btn);
    }
  }

  // --- Expandable Multi-Arm Manager ---
  function addArm(label, mode) {
    if (arms.length >= 6) {
      log("Max 6 arms in viewer preview");
      return;
    }
    const idx = arms.length;
    const armMode = mode || (idx === 0 ? "master" : (elArmMode ? elArmMode.value : "ganged"));
    arms.push({
      label: label || `Arm #${idx + 1}`,
      mode: armMode,
      turns: telemetry.turns,
      done: telemetry.turns >= cfg.turns,
    });
    renderArms();
    sync3D();
    if (winder3D && idx >= 2) winder3D.focusWinder();
    log(`Added ${arms[idx].label} (${armMode}) — ${arms.length} arms active in 3D`);
  }

  function removeArm(idx) {
    if (idx <= 0 || idx >= arms.length) return;
    const removed = arms.splice(idx, 1)[0];
    renderArms();
    sync3D();
    log(`Removed ${removed.label}`);
  }

  function renderArms() {
    if (!elArmsList) return;
    elArmsList.innerHTML = "";
    arms.forEach((a, i) => {
      const li = document.createElement("li");
      li.style.display = "flex";
      li.style.justifyContent = "space-between";
      li.style.alignItems = "center";
      const span = document.createElement("span");
      span.textContent = `${a.label} — ${a.turns.toFixed(1)}/${cfg.turns} (${a.mode})`;
      li.appendChild(span);
      if (i > 0) {
        const rm = document.createElement("button");
        rm.textContent = "×";
        rm.title = `Remove ${a.label}`;
        rm.style.padding = "0 6px";
        rm.onclick = () => {
          removeArm(i);
          if (!simMode) send({ cmd: "REMOVE_ARM", arm: i });
        };
        li.appendChild(rm);
      }
      elArmsList.appendChild(li);
    });
  }

  // --- Web Serial ---
  async function connectSerial() {
    if (!navigator.serial) {
      log("Web Serial API requires Chrome/Edge on localhost");
      return;
    }
    try {
      port = await navigator.serial.requestPort();
      await port.open({ baudRate: 115200 });
      simMode = false;
      running = false;
      if (simTimer) { clearInterval(simTimer); simTimer = null; }
      setState("CONNECTED");
      log("Serial connected @ 115200 baud");
      readLoop();
    } catch (e) {
      log("Serial error: " + e.message);
    }
  }

  async function readLoop() {
    if (!port || !port.readable) return;
    reader = port.readable.getReader();
    const dec = new TextDecoder();
    let buf = "";
    try {
      while (true) {
        const { value, done } = await reader.read();
        if (done) break;
        buf += dec.decode(value, { stream: true });
        const lines = buf.split("\n");
        buf = lines.pop();
        for (const l of lines) {
          if (l.trim()) parseTelemetry(l.trim());
        }
      }
    } catch (e) {
      log("Read error: " + e.message);
    } finally {
      reader.releaseLock();
    }
  }

  function parseTelemetry(line) {
    try {
      const t = JSON.parse(line);
      if (t.type === "telemetry" || t.type === "TELEMETRY") {
        telemetry.turns = Number(t.turns ?? telemetry.turns);
        telemetry.layer = Number(t.layer ?? telemetry.layer);
        telemetry.travMm = Number(t.trav_mm ?? telemetry.travMm);
        telemetry.travDir = Number(t.trav_dir ?? telemetry.travDir);
        telemetry.rpm = Number(t.rpm ?? telemetry.rpm);
        if (t.state) setState(t.state);
        if (Array.isArray(t.arms) && t.arms.length) {
          arms = t.arms.map((a, i) => ({
            label: `Arm #${(a.id ?? i) + 1}`,
            mode: a.mode || (i === 0 ? "master" : "ganged"),
            turns: Number(a.turns ?? telemetry.turns),
            done: Boolean(a.done),
          }));
          renderArms();
        }
        updateTelemetryUI();
      } else {
        log("← " + line);
        if (t.event === "DONE" || t.type === "DONE") {
          running = false;
          setState("DONE");
          updateTelemetryUI();
        }
      }
    } catch {
      log("← " + line);
    }
  }

  // --- Built-in Real-Time Physics Simulator ---
  function resetRunState() {
    running = false;
    if (simTimer) { clearInterval(simTimer); simTimer = null; }
    telemetry = { turns: 0, layer: 1, travMm: 0, travDir: 1, rpm: 0, done: false };
    arms.forEach((a) => { a.turns = 0; a.done = false; });
    setState("IDLE");
    renderArms();
    updateTelemetryUI();
  }

  function handleSimCmd(cmd) {
    log("SIM → " + JSON.stringify(cmd));
    switch (cmd.cmd) {
      case "CONFIG":
        readInputs();
        updateTelemetryUI();
        break;
      case "HOME":
        resetRunState();
        setState("HOMED");
        updateTelemetryUI();
        break;
      case "START":
        readInputs();
        if (telemetry.turns >= cfg.turns) resetRunState();
        running = true;
        setState("RUNNING");
        if (winder3D) winder3D.focusWinder();
        startSim();
        break;
      case "PAUSE":
        if (running) {
          running = false;
          telemetry.rpm = 0;
          setState("PAUSED");
          updateTelemetryUI();
        } else if (simStateLabel === "PAUSED") {
          running = true;
          setState("RUNNING");
          startSim();
        }
        break;
      case "RESUME":
        running = true;
        setState("RUNNING");
        startSim();
        break;
      case "STOP":
        running = false;
        telemetry.rpm = 0;
        if (simTimer) { clearInterval(simTimer); simTimer = null; }
        setState("STOPPED");
        updateTelemetryUI();
        break;
      case "JOG_SPINDLE": {
        telemetry.turns = Math.min(cfg.turns, telemetry.turns + 0.5);
        const ratio = Math.max(2, cfg.camRatio || 10);
        const camPhase = (telemetry.turns % ratio) / ratio;
        const tpl = turnsPerLayer();
        telemetry.layer = Math.floor(telemetry.turns / tpl) + 1;
        telemetry.travDir = camPhase <= 0.5 ? 1 : -1;
        telemetry.travMm = camPhase <= 0.5 ? (camPhase * 2) * cfg.width : ((1 - camPhase) * 2) * cfg.width;
        arms.forEach((a) => { a.turns = telemetry.turns; a.done = a.turns >= cfg.turns; });
        renderArms();
        updateTelemetryUI();
        break;
      }
      case "JOG_TRAV":
        telemetry.travDir = cmd.dir >= 0 ? 1 : -1;
        telemetry.travMm = Math.max(0, Math.min(cfg.width, telemetry.travMm + telemetry.travDir * 1.25));
        updateTelemetryUI();
        break;
      case "ADD_ARM":
        addArm(undefined, cmd.mode);
        break;
      case "REMOVE_ARM":
        removeArm(cmd.arm ?? arms.length - 1);
        break;
    }
  }

  function startSim() {
    if (simTimer) return;
    simTimer = setInterval(simTick, 1000 / 30);
  }

  function simTick() {
    if (!running) {
      clearInterval(simTimer);
      simTimer = null;
      return;
    }
    simFrame++;
    const speedMul = elSimSpeed ? parseFloat(elSimSpeed.value) || 1 : 1;
    const baseRpm = 45 + (cfg.spwm / 255) * 65; // realistic yellow TT motor 60-110 RPM
    telemetry.rpm = baseRpm * speedMul;
    const dTurns = (telemetry.rpm / 60) * (1 / 30);
    telemetry.turns = Math.min(cfg.turns, telemetry.turns + dTurns);

    // Exact axial face-cam triangle wave (1 cam revolution = camRatio turns = 2 layers)
    const ratio = Math.max(2, cfg.camRatio || 10);
    const camPhase = (telemetry.turns % ratio) / ratio;
    const tpl = turnsPerLayer();
    telemetry.layer = Math.floor(telemetry.turns / tpl) + 1;
    telemetry.travDir = camPhase <= 0.5 ? 1 : -1;
    telemetry.travMm = camPhase <= 0.5 ? (camPhase * 2) * cfg.width : ((1 - camPhase) * 2) * cfg.width;

    arms.forEach((a) => {
      a.turns = telemetry.turns;
      a.done = a.turns >= cfg.turns;
    });

    renderArms();
    updateTelemetryUI();

    if (telemetry.turns >= cfg.turns) {
      running = false;
      telemetry.rpm = 0;
      clearInterval(simTimer);
      simTimer = null;
      setState("DONE");
      log(`DONE — auto-stopped with L293D active brake at ${cfg.turns} turns across ${arms.length} arm(s)`);
      updateTelemetryUI();
    }
  }

  // --- 2D Cross-Section Preview Canvas ---
  function drawSim2D() {
    if (!elCanvas) return;
    const ctx = elCanvas.getContext("2d");
    const W = elCanvas.width, H = elCanvas.height;
    ctx.clearRect(0, 0, W, H);

    const bx = 46, bw = W - 92, by = 30, bh = 84;
    ctx.fillStyle = "#1c2430";
    ctx.fillRect(bx, by, bw, bh);
    ctx.strokeStyle = "#415168";
    ctx.strokeRect(bx, by, bw, bh);

    // Draw wound copper turns neatly across layers (L->R odd, R->L even)
    const tpl = turnsPerLayer();
    const wholeTurns = Math.min(Math.floor(telemetry.turns), cfg.turns);
    const turnW = bw / Math.max(1, tpl);
    for (let i = 0; i < wholeTurns; i++) {
      const lyr = Math.floor(i / tpl);
      const pos = i % tpl;
      const x = lyr % 2 === 0 ? bx + pos * turnW : bx + bw - (pos + 1) * turnW;
      const y = by + bh - (lyr + 1) * 14;
      ctx.fillStyle = lyr % 2 === 0 ? "#d97724" : "#f59e0b";
      ctx.fillRect(x + 1, Math.max(by + 2, y), Math.max(2, turnW - 2), 11);
    }

    // Moving wire guide carriage bar
    const travFrac = cfg.width > 0 ? telemetry.travMm / cfg.width : 0;
    const travX = bx + travFrac * bw;
    ctx.fillStyle = "#ef4444";
    ctx.fillRect(travX - 3, by - 12, 6, bh + 20);

    // Left & Right limit switch indicators
    ctx.fillStyle = travFrac < 0.04 ? "#ff5533" : "#3fb950";
    ctx.fillRect(bx - 12, by, 7, bh);
    ctx.fillStyle = travFrac > 0.96 ? "#ff5533" : "#1f3a28";
    ctx.fillRect(bx + bw + 5, by, 7, bh);

    // 20-slot optical encoder wheel preview
    const cx = W / 2, cy = H - 34, r = 24;
    ctx.beginPath();
    ctx.arc(cx, cy, r, 0, Math.PI * 2);
    ctx.strokeStyle = "#38bdf8";
    ctx.lineWidth = 1.5;
    ctx.stroke();
    const angle0 = telemetry.turns * Math.PI * 2;
    for (let s = 0; s < cfg.slots; s++) {
      const a = (s / cfg.slots) * Math.PI * 2 + angle0;
      ctx.beginPath();
      ctx.moveTo(cx + Math.cos(a) * (r - 6), cy + Math.sin(a) * (r - 6));
      ctx.lineTo(cx + Math.cos(a) * r, cy + Math.sin(a) * r);
      ctx.strokeStyle = "#7dd3fc";
      ctx.stroke();
    }
    ctx.fillStyle = "#9fb0c3";
    ctx.font = "11px ui-monospace, Menlo, monospace";
    ctx.fillText(`20-slot enc · ${arms.length} arm(s)`, 10, H - 10);
  }

  // --- Event Bindings ---
  function bind() {
    const on = (id, ev, fn) => { const el = $(id); if (el) el.addEventListener(ev, fn); };
    on("w-connect", "click", connectSerial);
    on("w-mode", "click", () => { simMode = true; setState("SIM"); log("Switched to Simulator mode"); updateTelemetryUI(); });
    on("w-apply", "click", () => { readInputs(); send({ cmd: "CONFIG", target_turns: cfg.turns, wire_od_mm: cfg.wire, bobbin_width_mm: cfg.width, cam_gear_ratio: cfg.camRatio, spindle_pwm: cfg.spwm, enc_slots: cfg.slots }); });
    on("w-home", "click", () => send({ cmd: "HOME" }));
    on("w-start", "click", () => { readInputs(); send({ cmd: "START" }); });
    on("w-pause", "click", () => send({ cmd: "PAUSE" }));
    on("w-stop", "click", () => send({ cmd: "STOP" }));
    on("w-jog-r", "click", () => send({ cmd: "JOG_SPINDLE", ms: 180 }));
    on("w-add-arm", "click", () => {
      const mode = elArmMode ? elArmMode.value : "geared";
      if (!simMode) addArm(undefined, mode);
      send({ cmd: "ADD_ARM", mode });
    });
    on("w-clear-log", "click", () => { if (elConsole) elConsole.textContent = ""; });
  }

  renderPresets();
  addArm("Bay #1", "geared-master");
  addArm("Bay #2", "geared-24t");
  bind();
  setState("IDLE");
  updateTelemetryUI();
  log("Winder ready — open Coil Winder tab & click Start to watch 3D live winding");
}
