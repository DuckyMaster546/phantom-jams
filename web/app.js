(function () {
  "use strict";
  const Sim = window.PhantomSim;
  const road = document.getElementById("road");
  const space = document.getElementById("space");
  const roadCtx = road.getContext("2d");
  const spaceCtx = space.getContext("2d");

  const controllerEl = document.getElementById("controller");
  const penEl = document.getElementById("penetration");
  const cutEl = document.getElementById("cutins");
  const latEl = document.getElementById("latency");
  const spoofEl = document.getElementById("spoofer");
  const playEl = document.getElementById("play");

  let playing = true;
  let sim = makeSim();
  let last = performance.now();
  let acc = 0;
  const SIM_SPEED = 8; // simulated seconds per real second

  function makeSim() {
    return new Sim.CorridorSim({
      seed: 42,
      controller: controllerEl.value,
      penetration: Number(penEl.value) / 100,
      latencyS: Number(latEl.value),
      cutins: cutEl.checked,
      spoofer: spoofEl.checked,
    });
  }

  function speedColor(v) {
    const t = Math.max(0, Math.min(1, v / 28));
    let r, g, b;
    if (t < 0.5) {
      const u = t / 0.5;
      r = 226 + (224 - 226) * u;
      g = 61 + (177 - 61) * u;
      b = 61 + (58 - 61) * u;
    } else {
      const u = (t - 0.5) / 0.5;
      r = 224 + (60 - 224) * u;
      g = 177 + (190 - 177) * u;
      b = 58 + (106 - 58) * u;
    }
    return "rgb(" + Math.round(r) + "," + Math.round(g) + "," + Math.round(b) + ")";
  }

  function drawRoad() {
    const w = road.width;
    const h = road.height;
    const cx = w / 2;
    const cy = h / 2;
    const radius = Math.min(w, h) * 0.38;
    roadCtx.clearRect(0, 0, w, h);
    roadCtx.fillStyle = "#0b1117";
    roadCtx.fillRect(0, 0, w, h);

    roadCtx.beginPath();
    roadCtx.arc(cx, cy, radius + 18, 0, Math.PI * 2);
    roadCtx.arc(cx, cy, radius - 18, 0, Math.PI * 2, true);
    roadCtx.fillStyle = "#1c2833";
    roadCtx.fill();
    roadCtx.beginPath();
    roadCtx.arc(cx, cy, radius, 0, Math.PI * 2);
    roadCtx.strokeStyle = "#3d5163";
    roadCtx.setLineDash([8, 10]);
    roadCtx.lineWidth = 2;
    roadCtx.stroke();
    roadCtx.setLineDash([]);

    const L = Sim.CFG.roadLengthM;
    for (let i = 0; i < sim.x.length; i++) {
      const ang = (sim.x[i] / L) * Math.PI * 2 - Math.PI / 2;
      const px = cx + Math.cos(ang) * radius;
      const py = cy + Math.sin(ang) * radius;
      roadCtx.beginPath();
      roadCtx.arc(px, py, sim.isAv[i] ? 7 : 5.5, 0, Math.PI * 2);
      roadCtx.fillStyle = speedColor(sim.v[i]);
      roadCtx.fill();
      if (sim.isAv[i]) {
        roadCtx.lineWidth = 2.5;
        roadCtx.strokeStyle = "#7cc4ff";
        roadCtx.stroke();
      }
      if (sim.spoofer && sim.isAttacker[i]) {
        roadCtx.beginPath();
        roadCtx.arc(px, py, 10, 0, Math.PI * 2);
        roadCtx.strokeStyle = "#c084fc";
        roadCtx.lineWidth = 2;
        roadCtx.stroke();
      }
      if (sim.brakeTapId === sim.ids[i] && sim.t < sim.brakeTapUntil) {
        roadCtx.beginPath();
        roadCtx.arc(px, py, 12, 0, Math.PI * 2);
        roadCtx.strokeStyle = "#ffffff";
        roadCtx.lineWidth = 2;
        roadCtx.stroke();
      }
    }

    roadCtx.fillStyle = "#e7eef5";
    roadCtx.font = "22px Segoe UI, sans-serif";
    roadCtx.textAlign = "center";
    const label = sim.controller === "human" ? "All Human" : sim.controller === "resilient_cloud" ? "Resilient Cloud" : "Cloud Look-Ahead";
    roadCtx.fillText(label, cx, cy - 8);
    roadCtx.fillStyle = "#9db0c2";
    roadCtx.font = "16px Segoe UI, sans-serif";
    roadCtx.fillText(sim.nAv + " self-driving cars", cx, cy + 18);
  }

  function drawSpace() {
    const w = space.width;
    const h = space.height;
    spaceCtx.fillStyle = "#0b1117";
    spaceCtx.fillRect(0, 0, w, h);
    const samples = sim.samples;
    if (!samples.length) return;
    const t1 = samples[samples.length - 1].t;
    const span = 180;
    const t0 = t1 - span;
    const L = Sim.CFG.roadLengthM;
    for (let s = 0; s < samples.length; s++) {
      const sample = samples[s];
      const y = ((sample.t - t0) / span) * h;
      if (y < -2 || y > h + 2) continue;
      for (let i = 0; i < sample.x.length; i++) {
        const x = (sample.x[i] / L) * w;
        spaceCtx.fillStyle = speedColor(sample.v[i]);
        const size = sample.av[i] ? 3.2 : 2.2;
        spaceCtx.fillRect(x, y, size, 2.2);
        if (sample.av[i]) {
          spaceCtx.fillStyle = "#7cc4ff";
          spaceCtx.fillRect(x, y, 1.2, 2.2);
        }
      }
    }
    spaceCtx.fillStyle = "#9db0c2";
    spaceCtx.font = "14px Segoe UI, sans-serif";
    spaceCtx.fillText("0 m", 8, h - 8);
    spaceCtx.fillText("2 km", w - 42, h - 8);
  }

  function drawKpis() {
    const k = sim.kpis(60);
    document.getElementById("kpiThru").textContent = Math.round(k.throughputVph).toLocaleString("en-US");
    document.getElementById("kpiStd").textContent = k.speedStdKmh.toFixed(1);
    document.getElementById("kpiHard").textContent = String(k.hardBrakes);
    document.getElementById("kpiCut").textContent = String(k.cutins);
    document.getElementById("kpiTime").textContent = k.t.toFixed(0) + " s";
    let state = "human drivers only";
    if (sim.controller !== "human" && sim.nAv > 0) {
      state = k.avActive ? "self-driving control on" : "waves forming, AVs wait until 120 s";
    }
    if (sim.fleetAlerted) state += " · cut-in alert active";
    document.getElementById("kpiState").textContent = state;
  }

  function frame(now) {
    const dtReal = Math.min(0.1, (now - last) / 1000);
    last = now;
    if (playing) {
      acc += dtReal * SIM_SPEED;
      let steps = 0;
      while (acc >= Sim.CFG.dt && steps < 40) {
        sim.step();
        acc -= Sim.CFG.dt;
        steps += 1;
      }
    }
    drawRoad();
    drawSpace();
    drawKpis();
    requestAnimationFrame(frame);
  }

  function syncLabels() {
    document.getElementById("avLabel").textContent = penEl.value + "%";
    document.getElementById("latLabel").textContent = Number(latEl.value).toFixed(1) + " s";
  }

  controllerEl.addEventListener("change", function () {
    sim = makeSim();
  });
  penEl.addEventListener("input", syncLabels);
  penEl.addEventListener("change", function () {
    sim = makeSim();
  });
  cutEl.addEventListener("change", function () {
    sim.cutins = cutEl.checked;
  });
  latEl.addEventListener("input", function () {
    syncLabels();
    sim.latencyS = Number(latEl.value);
  });
  spoofEl.addEventListener("change", function () {
    sim.setSpoofer(spoofEl.checked);
  });
  document.getElementById("brake").addEventListener("click", function () {
    sim.triggerBrakeTap();
  });
  playEl.addEventListener("click", function () {
    playing = !playing;
    playEl.textContent = playing ? "Pause" : "Play";
  });
  document.getElementById("reset").addEventListener("click", function () {
    sim = makeSim();
    playing = true;
    playEl.textContent = "Pause";
  });

  syncLabels();
  requestAnimationFrame(frame);
})();
