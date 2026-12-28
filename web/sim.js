/* Browser port of the 100-car single-lane loop in phase2_sim, phase3_resilient,
 * and phase3_adversarial. Vanilla JS, no dependencies.
 *
 * The equations and constants match the Python corridor. The random draws do
 * not: this file uses its own seeded generator, so a run here is the same
 * model, not a bit-for-bit replay of a Python seed.
 */
(function (root) {
  "use strict";

  const CFG = {
    nCars: 100,
    roadLengthM: 2000,
    carLengthM: 5,
    dt: 0.1,
    avActivateS: 120,
    idmV0Mean: 30,
    idmV0Std: 2,
    idmTMean: 1.0,
    idmTStd: 0.12,
    idmS0: 2.0,
    idmAMean: 0.65,
    idmAStd: 0.08,
    idmBMean: 1.6,
    idmBStd: 0.15,
    idmDelta: 4.0,
    perturbDropMps: 3.0,
    humanNoiseStd: 0.08,
    cutinGapThresholdM: 28.0,
    cutinRatePerS: 0.35,
    cutinCooldownS: 6.0,
    cutinMinClearanceM: 8.0,
    aEmergencyMin: -6.0,
    aMaxPhys: 2.5,
    hardBrakeThreshold: -2.0,
    uEmaTauS: 25.0,
    aMinComfort: -3.0,
    aMaxComfort: 1.5,
    fsDx1: 4.5,
    fsDx2: 8.5,
    fsDx3: 14.0,
    fsD1: 1.5,
    fsD2: 1.0,
    fsD3: 0.5,
    fsKp: 0.55,
    cloudMinM: 250.0,
    cloudMaxM: 550.0,
    cloudAlpha: 0.7,
    cloudAnticipationGain: 0.3,
    cutinDropM: 4.0,
    resilientT: 1.4,
    resilientS0: 2.5,
    resilientA: 0.8,
    resilientB: 1.6,
    spoofSpeedMps: 0.0,
    nAttackers: 2,
    brakeTapDecel: -3.0,
    brakeTapDurationS: 3.0,
    maxLatencyS: 10.0,
  };

  function mulberry32(seed) {
    let a = seed >>> 0;
    return function () {
      a |= 0;
      a = (a + 0x6d2b79f5) | 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  function makeRng(seed) {
    const next = mulberry32(seed);
    let spare = null;
    return {
      random: next,
      normal: function (mean, std) {
        if (spare !== null) {
          const v = spare;
          spare = null;
          return mean + std * v;
        }
        let u = 0;
        let v = 0;
        while (u === 0) u = next();
        while (v === 0) v = next();
        const mag = Math.sqrt(-2.0 * Math.log(u));
        spare = mag * Math.sin(2.0 * Math.PI * v);
        return mean + std * mag * Math.cos(2.0 * Math.PI * v);
      },
    };
  }

  function clip(x, lo, hi) {
    return Math.min(hi, Math.max(lo, x));
  }

  function equilibriumSpeed() {
    const meanGap = CFG.roadLengthM / CFG.nCars - CFG.carLengthM;
    let lo = 0;
    let hi = CFG.idmV0Mean;
    for (let i = 0; i < 80; i++) {
      const mid = 0.5 * (lo + hi);
      const sStar = CFG.idmS0 + mid * CFG.idmTMean;
      const acc = 1.0 - Math.pow(mid / CFG.idmV0Mean, CFG.idmDelta) - Math.pow(sStar / meanGap, 2);
      if (acc > 0) lo = mid;
      else hi = mid;
    }
    return 0.5 * (lo + hi);
  }

  function mod(a, m) {
    return ((a % m) + m) % m;
  }

  class CorridorSim {
    constructor(options) {
      const opt = options || {};
      this.seed = opt.seed == null ? 42 : opt.seed;
      this.controller = opt.controller || "human";
      this.penetration = opt.penetration == null ? 0.05 : opt.penetration;
      this.latencyS = opt.latencyS == null ? 2.0 : opt.latencyS;
      this.cutins = !!opt.cutins;
      this.spoofer = !!opt.spoofer;
      this.reset();
    }

    reset() {
      const n = CFG.nCars;
      this.rng = makeRng(this.seed);
      this.t = 0;
      this.stepIndex = 0;
      this.vEq = equilibriumSpeed();

      this.x = new Float64Array(n);
      this.v = new Float64Array(n);
      this.v0 = new Float64Array(n);
      this.T = new Float64Array(n);
      this.aMax = new Float64Array(n);
      this.b = new Float64Array(n);
      this.isAv = new Uint8Array(n);
      this.ids = new Int32Array(n);
      this.uEma = new Float64Array(n);
      this.cooldown = new Float64Array(n);
      this.isAttacker = new Uint8Array(n);
      this.wasHard = new Uint8Array(n);
      this.accel = new Float64Array(n);

      for (let i = 0; i < n; i++) {
        this.x[i] = (i * CFG.roadLengthM) / n;
        this.v[i] = this.vEq;
        this.v0[i] = clip(this.rng.normal(CFG.idmV0Mean, CFG.idmV0Std), 24, 36);
        this.T[i] = clip(this.rng.normal(CFG.idmTMean, CFG.idmTStd), 0.72, 1.4);
        this.aMax[i] = clip(this.rng.normal(CFG.idmAMean, CFG.idmAStd), 0.48, 0.95);
        this.b[i] = clip(this.rng.normal(CFG.idmBMean, CFG.idmBStd), 1.2, 2.2);
        this.ids[i] = i;
        this.uEma[i] = this.vEq;
      }
      this.v[0] = Math.max(this.v[0] - CFG.perturbDropMps, 1);
      this.v[1] = Math.max(this.v[1] - CFG.perturbDropMps, 1);
      this.v[2] = Math.max(this.v[2] - CFG.perturbDropMps, 1);

      this.nAv = this.controller === "human" ? 0 : Math.round(this.penetration * n);
      if (this.nAv > 0) {
        for (let k = 0; k < this.nAv; k++) {
          const idx = Math.floor((k * n) / this.nAv);
          this.isAv[idx] = 1;
        }
      }
      this.chooseAttackers();

      const bufLen = Math.round(CFG.maxLatencyS / CFG.dt) + 1;
      this.bufLen = bufLen;
      this.xBuf = [];
      this.vBuf = [];
      for (let i = 0; i < bufLen; i++) {
        this.xBuf.push(Float64Array.from(this.x));
        this.vBuf.push(Float64Array.from(this.v));
      }
      this.bufPtr = 0;

      this.prevGapById = new Map();
      this.fleetAlerted = false;
      this.hardBrakes = 0;
      this.cutinEvents = 0;
      this.collisions = 0;
      this.brakeTapUntil = -1;
      this.brakeTapId = -1;
      this.samples = [];
      this.recordSample();
    }

    chooseAttackers() {
      const n = CFG.nCars;
      this.isAttacker.fill(0);
      if (!this.spoofer) return;
      const count = CFG.nAttackers;
      for (let k = 0; k < count; k++) {
        let j = Math.floor((k * n) / count);
        for (let tries = 0; tries < n; tries++) {
          if (!this.isAv[j] && !this.isAttacker[j]) {
            this.isAttacker[j] = 1;
            break;
          }
          j = (j + 1) % n;
        }
      }
    }

    setSpoofer(on) {
      this.spoofer = !!on;
      this.chooseAttackers();
    }

    triggerBrakeTap() {
      // Brake one human car for 3 s, starting now. Prefer a non-AV.
      let pick = 0;
      for (let i = 0; i < CFG.nCars; i++) {
        if (!this.isAv[i]) {
          pick = i;
          break;
        }
      }
      this.brakeTapId = this.ids[pick];
      this.brakeTapUntil = this.t + CFG.brakeTapDurationS;
    }

    gaps() {
      const n = CFG.nCars;
      const L = CFG.roadLengthM;
      const gap = new Float64Array(n);
      for (let i = 0; i < n; i++) {
        const lead = (i + 1) % n;
        gap[i] = mod(this.x[lead] - this.x[i], L) - CFG.carLengthM;
      }
      return gap;
    }

    followerStopper(v, gap, vLead, uTarget) {
      const dvMinus = Math.min(vLead - v, 0);
      const dvSq = dvMinus * dvMinus;
      const dx1 = CFG.fsDx1 + (0.5 * dvSq) / CFG.fsD1;
      const dx2 = CFG.fsDx2 + (0.5 * dvSq) / CFG.fsD2;
      const dx3 = CFG.fsDx3 + (0.5 * dvSq) / CFG.fsD3;
      const vSafe = Math.min(Math.max(vLead, 0), uTarget);
      let vCmd;
      if (gap <= dx1) vCmd = 0;
      else if (gap <= dx2) vCmd = (vSafe * (gap - dx1)) / Math.max(dx2 - dx1, 1e-6);
      else if (gap <= dx3) vCmd = vSafe + (uTarget - vSafe) * ((gap - dx2) / Math.max(dx3 - dx2, 1e-6));
      else vCmd = uTarget;
      return clip(CFG.fsKp * (vCmd - v), CFG.aMinComfort, CFG.aMaxComfort);
    }

    cloudLookahead(v, gap, vLead, uTarget, vDown) {
      let uEff = (1 - CFG.cloudAlpha) * uTarget + CFG.cloudAlpha * Math.min(vDown, uTarget * 1.15);
      uEff = Math.max(uEff, 1);
      const aBase = this.followerStopper(v, gap, vLead, uEff);
      const excess = Math.max(v - vDown, 0);
      const aAnticipate = -CFG.cloudAnticipationGain * excess;
      const a = excess > 0.4 ? Math.min(aBase, 0.45 * aBase + 0.55 * aAnticipate) : aBase;
      return clip(a, CFG.aMinComfort, CFG.aMaxComfort);
    }

    idm(i, gap, vLead) {
      const v = this.v[i];
      const safeGap = Math.max(gap, 0.25);
      const closing = v - vLead;
      const sStar =
        CFG.idmS0 +
        Math.max(0, v * this.T[i] + (v * closing) / (2 * Math.sqrt(this.aMax[i] * this.b[i])));
      return this.aMax[i] * (1 - Math.pow(v / this.v0[i], CFG.idmDelta) - Math.pow(sStar / safeGap, 2));
    }

    resilientIdm(i, gap, vLead) {
      const v = this.v[i];
      const safeGap = Math.max(gap, 0.25);
      const vTarget = Math.max(this.uEma[i], 1);
      const sStar =
        CFG.resilientS0 +
        Math.max(
          0,
          v * CFG.resilientT + (v * (v - vLead)) / (2 * Math.sqrt(CFG.resilientA * CFG.resilientB))
        );
      const a = CFG.resilientA * (1 - Math.pow(v / vTarget, 4) - Math.pow(sStar / safeGap, 2));
      return clip(a, CFG.aMinComfort, CFG.aMaxComfort);
    }

    downstream(avIndex, xDelayed, vDelayed, gapFallback) {
      const n = CFG.nCars;
      const L = CFG.roadLengthM;
      let sum = 0;
      let count = 0;
      for (let j = 0; j < n; j++) {
        const dist = mod(xDelayed[j] - this.x[avIndex], L);
        if (dist >= CFG.cloudMinM && dist <= CFG.cloudMaxM) {
          sum += vDelayed[j];
          count += 1;
        }
      }
      return count ? sum / count : gapFallback;
    }

    safetyShield(a, gap, vLead) {
      const n = CFG.nCars;
      const dt = CFG.dt;
      for (let i = 0; i < n; i++) {
        let ai = clip(a[i], CFG.aEmergencyMin, CFG.aMaxPhys);
        const closing = Math.max(this.v[i] - vLead[i], 0);
        const safeStop = 1.2 + 0.35 * this.v[i] + (closing * closing) / (2 * 4.5);
        if (gap[i] < safeStop) {
          const avail = Math.max(gap[i] - 0.8, 0.15);
          let aReq = -(closing * closing) / (2 * avail) - 0.8 * closing;
          if (gap[i] < 2.0) aReq = Math.min(aReq, -4.5);
          ai = Math.min(ai, Math.max(aReq, CFG.aEmergencyMin));
        }
        const maxVNext = Math.max((gap[i] - 0.3) / dt + vLead[i], 0);
        const aStepCap = (maxVNext - this.v[i]) / dt;
        ai = Math.min(ai, aStepCap);
        a[i] = clip(ai, CFG.aEmergencyMin, CFG.aMaxPhys);
      }
    }

    attemptCutin(gap) {
      const n = CFG.nCars;
      const L = CFG.roadLengthM;
      const candidates = [];
      for (let i = 0; i < n; i++) {
        if (this.isAv[i] && this.cooldown[i] <= 0 && gap[i] >= CFG.cutinGapThresholdM) candidates.push(i);
      }
      if (!candidates.length) return 0;
      const prob = 1 - Math.exp(-CFG.cutinRatePerS * CFG.dt);
      const triggered = [];
      for (let k = 0; k < candidates.length; k++) {
        if (this.rng.random() < prob) triggered.push(candidates[k]);
      }
      if (!triggered.length) return 0;
      const avI = triggered[0];
      const gAv = gap[avI];
      if (gAv < 2 * CFG.cutinMinClearanceM + CFG.carLengthM) return 0;

      let donor = -1;
      let bestGap = -Infinity;
      for (let i = 0; i < n; i++) {
        const lead = (i + 1) % n;
        const follow = (i - 1 + n) % n;
        if (!this.isAv[i] && !this.isAv[lead] && !this.isAv[follow] && gap[i] > bestGap) {
          bestGap = gap[i];
          donor = i;
        }
      }
      if (donor < 0) return 0;

      let offset = 0.38 * (gAv + CFG.carLengthM);
      offset = clip(offset, CFG.carLengthM + CFG.cutinMinClearanceM, gAv - CFG.cutinMinClearanceM);
      const leadI = (avI + 1) % n;
      const newX = mod(this.x[avI] + offset, L);
      const newV = clip(Math.min(this.v[avI], this.v[leadI]) * 0.8, 1, 28);
      this.x[donor] = newX;
      this.v[donor] = newV;
      this.cooldown[avI] = CFG.cutinCooldownS;

      const order = Array.from({ length: n }, (_, i) => i);
      order.sort((a, b) => this.x[a] - this.x[b] || a - b);
      const take = (arr) => {
        const out = arr.slice();
        for (let k = 0; k < n; k++) out[k] = arr[order[k]];
        return out;
      };
      this.x = take(this.x);
      this.v = take(this.v);
      this.isAv = take(this.isAv);
      this.uEma = take(this.uEma);
      this.cooldown = take(this.cooldown);
      this.v0 = take(this.v0);
      this.T = take(this.T);
      this.aMax = take(this.aMax);
      this.b = take(this.b);
      this.ids = take(this.ids);
      this.isAttacker = take(this.isAttacker);
      this.wasHard = take(this.wasHard);
      this.accel = take(this.accel);
      // Match Python: the delayed telemetry buffer is not re-sorted after a cut-in.
      return 1;
    }

    step() {
      const n = CFG.nCars;
      const L = CFG.roadLengthM;
      const dt = CFG.dt;
      const tNow = this.stepIndex * dt;
      const avActive = this.stepIndex >= Math.round(CFG.avActivateS / dt) && this.nAv > 0 && this.controller !== "human";

      const vReport = new Float64Array(n);
      const spoofing = this.spoofer && tNow >= CFG.avActivateS;
      for (let i = 0; i < n; i++) {
        vReport[i] = spoofing && this.isAttacker[i] ? CFG.spoofSpeedMps : this.v[i];
      }
      this.xBuf[this.bufPtr] = Float64Array.from(this.x);
      this.vBuf[this.bufPtr] = vReport;
      const delaySteps = Math.round(clip(this.latencyS, 0, CFG.maxLatencyS) / dt);
      const delayedPtr = mod(this.bufPtr - delaySteps, this.bufLen);
      const xDelayed = this.xBuf[delayedPtr];
      const vDelayed = this.vBuf[delayedPtr];
      this.bufPtr = (this.bufPtr + 1) % this.bufLen;

      const gap = this.gaps();
      const vLead = new Float64Array(n);
      for (let i = 0; i < n; i++) vLead[i] = this.v[(i + 1) % n];

      let minGap = Infinity;
      for (let i = 0; i < n; i++) if (gap[i] < minGap) minGap = gap[i];
      if (minGap <= 0) {
        for (let i = 0; i < n; i++) if (gap[i] <= 0) this.collisions += 1;
      }

      const emaAlpha = dt / Math.max(CFG.uEmaTauS, dt);
      for (let i = 0; i < n; i++) {
        this.uEma[i] = clip((1 - emaAlpha) * this.uEma[i] + emaAlpha * vLead[i], 0.85 * this.vEq, 1.1 * this.vEq);
      }

      const a = new Float64Array(n);
      for (let i = 0; i < n; i++) {
        a[i] = this.idm(i, gap[i], vLead[i]) + this.rng.normal(0, CFG.humanNoiseStd);
      }

      if (this.brakeTapId >= 0 && tNow < this.brakeTapUntil) {
        for (let i = 0; i < n; i++) {
          if (this.ids[i] === this.brakeTapId) a[i] = Math.min(a[i], CFG.brakeTapDecel);
        }
      }

      if (avActive) {
        const detections = [];
        for (let i = 0; i < n; i++) {
          if (!this.isAv[i]) continue;
          const vDown = this.downstream(i, xDelayed, vDelayed, this.uEma[i]);
          let ai = this.cloudLookahead(this.v[i], gap[i], vLead[i], this.uEma[i], vDown);
          if (this.controller === "resilient_cloud") {
            const id = this.ids[i];
            const prev = this.prevGapById.get(id);
            if (prev != null && prev - gap[i] > CFG.cutinDropM) this.fleetAlerted = true;
            this.prevGapById.set(id, gap[i]);
            if (this.fleetAlerted) ai = this.resilientIdm(i, gap[i], vLead[i]);
          }
          a[i] = ai;
          detections.push(i);
        }
      }

      this.safetyShield(a, gap, vLead);

      for (let i = 0; i < n; i++) {
        const hb = a[i] < CFG.hardBrakeThreshold;
        if (hb && !this.wasHard[i]) this.hardBrakes += 1;
        this.wasHard[i] = hb ? 1 : 0;
        this.accel[i] = a[i];
      }

      for (let i = 0; i < n; i++) {
        const vNext = Math.max(0, this.v[i] + a[i] * dt);
        this.x[i] = mod(this.x[i] + 0.5 * (this.v[i] + vNext) * dt, L);
        this.v[i] = vNext;
        this.cooldown[i] = Math.max(0, this.cooldown[i] - dt);
      }

      if (this.cutins && avActive) {
        const gapAfter = this.gaps();
        const did = this.attemptCutin(gapAfter);
        if (did) {
          this.cutinEvents += did;
          this.wasHard.fill(0);
        }
      }

      this.stepIndex += 1;
      this.t = this.stepIndex * dt;
      if (this.stepIndex % 2 === 0) this.recordSample();
    }

    recordSample() {
      const n = CFG.nCars;
      const xs = new Float32Array(n);
      const vs = new Float32Array(n);
      const av = new Uint8Array(n);
      const att = new Uint8Array(n);
      for (let i = 0; i < n; i++) {
        xs[i] = this.x[i];
        vs[i] = this.v[i];
        av[i] = this.isAv[i];
        att[i] = this.isAttacker[i];
      }
      this.samples.push({ t: this.t, x: xs, v: vs, av: av, att: att });
      const keepS = 180;
      while (this.samples.length > 2 && this.t - this.samples[0].t > keepS) this.samples.shift();
    }

    kpis(windowS) {
      const win = windowS == null ? 60 : windowS;
      const n = CFG.nCars;
      let speedSum = 0;
      let speedSq = 0;
      let count = 0;
      for (let s = 0; s < this.samples.length; s++) {
        const sample = this.samples[s];
        if (this.t - sample.t > win) continue;
        for (let i = 0; i < n; i++) {
          speedSum += sample.v[i];
          speedSq += sample.v[i] * sample.v[i];
          count += 1;
        }
      }
      const mean = count ? speedSum / count : 0;
      const variance = count ? Math.max(0, speedSq / count - mean * mean) : 0;
      const density = n / CFG.roadLengthM;
      return {
        throughputVph: density * mean * 3600,
        speedStdKmh: Math.sqrt(variance) * 3.6,
        meanSpeedKmh: mean * 3.6,
        hardBrakes: this.hardBrakes,
        cutins: this.cutinEvents,
        collisions: this.collisions,
        t: this.t,
        nAv: this.nAv,
        avActive: this.t >= CFG.avActivateS && this.nAv > 0 && this.controller !== "human",
      };
    }
  }

  const api = { CFG, CorridorSim, equilibriumSpeed };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  root.PhantomSim = api;
})(typeof window !== "undefined" ? window : globalThis);
