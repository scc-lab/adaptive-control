import { integrateTrajectory } from "../shared/simulation.js";
import { PALETTE } from "../shared/svg.js";
import { mountSimulation } from "../shared/ui.js";

export const DEFAULT_PARAMS = {
  distAmp: 0,
  sigma: 0.1,
  projBound: 3,
  km: 5,
  K: 5,
  endTime: 30,
  logScale: true,
  gamma: 2,
  betaFilt: 1,
  betaMem: 0.1,
  d0: 1.0,
  x0: 1,
  thetaHat0: 0.5,
};

const TRUE_THETA = 2;
const LIMIT = 500;

export function disturbanceAt(t, distAmp, d0 = 1.0) {
  return distAmp * (d0 + Math.sin(t) + Math.sin(Math.PI * t) + Math.sin(Math.E * t));
}

function interpolateAt(samples, t, idx) {
  if (t <= samples[0].time) return samples[0].state[idx];
  const last = samples.length - 1;
  if (t >= samples[last].time) return samples[last].state[idx];
  let lo = 0;
  let hi = last;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (samples[mid].time <= t) lo = mid;
    else hi = mid;
  }
  const t0 = samples[lo].time;
  const t1 = samples[hi].time;
  const alpha = t1 > t0 ? (t - t0) / (t1 - t0) : 0;
  return samples[lo].state[idx] + alpha * (samples[hi].state[idx] - samples[lo].state[idx]);
}

function runMode(params, mode) {
  const { distAmp, sigma, projBound, km, K, endTime, gamma, betaFilt, betaMem, d0, x0, thetaHat0 } = params;
  return integrateTrajectory({
    initialState: [x0, thetaHat0, 0, 0, 0, 0],
    endTime,
    relativeTolerance: 1e-7,
    absoluteTolerance: 1e-9,
    maxStep: 0.05,
    derivative: (t, state) => {
      const [x, thetaHat, yf, uf1, scrY, scrU] = state;
      const xd = Math.sin(t);
      const xdDot = Math.cos(t);
      const e = xd - x;
      const Y = x * x;
      const u = -Y * thetaHat + K * e + xdDot;
      const d = disturbanceAt(t, distAmp, d0);
      const xDot = TRUE_THETA * Y + u + d;

      const uf = uf1 + betaFilt * x - betaFilt * Math.exp(-betaFilt * t) * x0;
      const yfDot = -betaFilt * yf + betaFilt * Y;
      const uf1Dot = -betaFilt * uf1 + betaFilt * (-u - betaFilt * x);
      const w = Math.exp(-betaMem * t);
      const scrYDot = w * yf * yf;
      const scrUDot = w * yf * uf;

      const raw = -gamma * Y * e;
      let thetaHatDot = raw;
      if (mode === "sigma") {
        thetaHatDot = raw - gamma * sigma * thetaHat;
      } else if (mode === "proj") {
        const epsP = 0.1;
        if (Math.abs(thetaHat) >= projBound - epsP && thetaHat * raw > 0) {
          const blend = Math.min(1, (Math.abs(thetaHat) - (projBound - epsP)) / epsP);
          thetaHatDot = raw * (1 - blend);
        }
      } else if (mode === "memory") {
        thetaHatDot = raw + km * gamma * (scrU - scrY * thetaHat);
      }

      return [xDot, thetaHatDot, yfDot, uf1Dot, scrYDot, scrUDot];
    },
    stopEvent: (_t, state) => Math.max(Math.abs(state[0]), Math.abs(state[1])) - LIMIT,
  });
}

export function simulateRobustComparison(params = DEFAULT_PARAMS) {
  return {
    sigma: runMode(params, "sigma"),
    proj: runMode(params, "proj"),
    memory: runMode(params, "memory"),
  };
}

function metricsFor(label, result) {
  const { samples, stopped } = result;
  const last = samples[samples.length - 1];
  const halfT = last.time / 2;
  let tailMaxE = 0;
  let maxHat = 0;
  for (const s of samples) {
    const e = Math.abs(Math.sin(s.time) - s.state[0]);
    if (s.time >= halfT && e > tailMaxE) tailMaxE = e;
    if (Math.abs(s.state[1]) > maxHat) maxHat = Math.abs(s.state[1]);
  }
  return {
    label,
    tailMaxE,
    finalE: Math.abs(Math.sin(last.time) - last.state[0]),
    maxHat,
    finalTilde: Math.abs(TRUE_THETA - last.state[1]),
    stopped,
    endTime: last.time,
  };
}

export function formatRobustCsv(params, runs) {
  const header =
    "time_seconds,disturbance_d,e_abs_sigma,e_abs_proj,e_abs_memory,theta_tilde_sigma,theta_tilde_proj,theta_tilde_memory";
  const dt = Math.max(0.05, params.endTime / 600);
  const lines = [];
  for (let i = 0; ; i++) {
    const t = Math.min(params.endTime, i * dt);
    const xd = Math.sin(t);
    const xs = interpolateAt(runs.sigma.samples, t, 0);
    const xp = interpolateAt(runs.proj.samples, t, 0);
    const xm = interpolateAt(runs.memory.samples, t, 0);
    const ts = Math.abs(TRUE_THETA - interpolateAt(runs.sigma.samples, t, 1));
    const tp = Math.abs(TRUE_THETA - interpolateAt(runs.proj.samples, t, 1));
    const tm = Math.abs(TRUE_THETA - interpolateAt(runs.memory.samples, t, 1));
    lines.push([
      t.toFixed(4),
      disturbanceAt(t, params.distAmp, params.d0),
      Math.abs(xd - xs),
      Math.abs(xd - xp),
      Math.abs(xd - xm),
      ts,
      tp,
      tm,
    ].join(","));
    if (t >= params.endTime) break;
  }
  return [header, ...lines, ""].join("\r\n");
}

export function buildViewModel(params = DEFAULT_PARAMS) {
  const runs = simulateRobustComparison(params);
  const mSig = metricsFor(`sigma-mod (sigma=${params.sigma})`, runs.sigma);
  const mProj = metricsFor(`Projection (B=${params.projBound})`, runs.proj);
  const mMem = metricsFor(`Memory (k_m=${params.km})`, runs.memory);
  const yScale = params.logScale === false ? "linear" : "log";

  const status =
    `A_d = ${params.distAmp.toFixed(1)}, K = ${params.K}, t_f = ${params.endTime} s. ` +
    `Final |theta_tilde|: sigma-mod = ${mSig.finalTilde.toExponential(2)}, ` +
    `projection = ${mProj.finalTilde.toExponential(2)}, memory = ${mMem.finalTilde.toExponential(2)}.`;

  return {
    status,
    tableCaption:
      "Comparison of sigma-modification, parameter projection, and memory modification. Tail max |e| uses the second half of the horizon.",
    tableRows: [mSig, mProj, mMem].map((m) => [
      m.stopped ? `${m.label} (cutoff ${m.endTime.toFixed(1)}s)` : m.label,
      m.tailMaxE.toExponential(2),
      m.finalE.toExponential(2),
      m.maxHat.toFixed(3),
      m.finalTilde.toExponential(2),
    ]),
    csv: formatRobustCsv(params, runs),
    csvFilename: "robust-modifications-comparison.csv",
    plots: [
      {
        title: "Tracking error |e(t)| = |x_d(t) - x(t)|",
        yLabel: "|e(t)|",
        yScale,
        logFloor: 1e-6,
        endTime: params.endTime,
        series: [
          {
            name: "sigma-modification",
            color: PALETTE.blue,
            points: runs.sigma.samples.map((s) => ({ t: s.time, y: Math.abs(Math.sin(s.time) - s.state[0]) })),
          },
          {
            name: "Parameter projection",
            color: PALETTE.orange,
            points: runs.proj.samples.map((s) => ({ t: s.time, y: Math.abs(Math.sin(s.time) - s.state[0]) })),
          },
          {
            name: "Memory modification",
            color: PALETTE.green,
            points: runs.memory.samples.map((s) => ({ t: s.time, y: Math.abs(Math.sin(s.time) - s.state[0]) })),
          },
        ],
      },
      {
        title: "Parameter estimation error |theta_tilde(t)| = |2 - theta_hat(t)|",
        yLabel: "|theta_tilde(t)|",
        yScale,
        logFloor: 1e-6,
        endTime: params.endTime,
        series: [
          {
            name: "sigma-modification",
            color: PALETTE.blue,
            points: runs.sigma.samples.map((s) => ({ t: s.time, y: Math.abs(TRUE_THETA - s.state[1]) })),
          },
          {
            name: "Parameter projection",
            color: PALETTE.orange,
            points: runs.proj.samples.map((s) => ({ t: s.time, y: Math.abs(TRUE_THETA - s.state[1]) })),
          },
          {
            name: "Memory modification",
            color: PALETTE.green,
            points: runs.memory.samples.map((s) => ({ t: s.time, y: Math.abs(TRUE_THETA - s.state[1]) })),
          },
        ],
      },
    ],
  };
}

if (typeof document !== "undefined") {
  mountSimulation({
    rootId: "robust-comparison-demo",
    initialState: {
      gamma: DEFAULT_PARAMS.gamma,
      betaFilt: DEFAULT_PARAMS.betaFilt,
      betaMem: DEFAULT_PARAMS.betaMem,
      d0: DEFAULT_PARAMS.d0,
      x0: DEFAULT_PARAMS.x0,
      thetaHat0: DEFAULT_PARAMS.thetaHat0,
    },
    controls: [
      { key: "distAmp", label: "Disturbance amplitude A_d", type: "range", min: 0, max: 2, step: 0.1, default: DEFAULT_PARAMS.distAmp },
      { key: "sigma", label: "sigma-mod gain sigma", type: "range", min: 0.01, max: 0.5, step: 0.01, default: DEFAULT_PARAMS.sigma },
      { key: "projBound", label: "Projection bound B (true theta = 2)", type: "range", min: 2.2, max: 8, step: 0.2, default: DEFAULT_PARAMS.projBound },
      { key: "km", label: "Memory gain k_m", type: "range", min: 1, max: 20, step: 1, default: DEFAULT_PARAMS.km },
      { key: "K", label: "Feedback gain K", type: "range", min: 1, max: 20, step: 1, default: DEFAULT_PARAMS.K },
      { key: "endTime", label: "Simulation horizon t_f (s)", type: "range", min: 15, max: 80, step: 5, default: DEFAULT_PARAMS.endTime },
      { key: "logScale", label: "Log scale y-axis", type: "checkbox", default: DEFAULT_PARAMS.logScale },
    ],
    presets: [
      { label: "Zero disturbance (A_d = 0: bias comparison)", values: { ...DEFAULT_PARAMS, distAmp: 0, K: 5, endTime: 30 } },
      { label: "Biased disturbance (A_d = 1, t_f = 60)", values: { ...DEFAULT_PARAMS, distAmp: 1, K: 5, endTime: 60 } },
      { label: "High gain (A_d = 1, K = 15)", values: { ...DEFAULT_PARAMS, distAmp: 1, K: 15, endTime: 40 } },
    ],
    tableColumns: ["Method", "Tail max |e|", "Final |e|", "Max |theta_hat|", "Final |theta_tilde|"],
    csvNote: "The CSV samples tracking and parameter errors for all three methods on a uniform grid.",
    run: buildViewModel,
  });
}
