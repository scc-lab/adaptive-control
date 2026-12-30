import { integrateTrajectory } from "../shared/simulation.js";
import { PALETTE } from "../shared/svg.js";
import { mountSimulation } from "../shared/ui.js";

export const DEFAULT_PARAMS = {
  sigma: 0.05,
  K: 5,
  gamma: 1,
  d0: 1.5,
  endTime: 200,
};

const TRUE_THETA = 2;
const LIMIT = 500;

export function disturbanceAt(t, d0) {
  return d0 + Math.sin(t) + Math.sin(Math.PI * t) + Math.sin(Math.E * t);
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

function runSigma(params, sigmaVal) {
  const { K, gamma, d0, endTime } = params;
  return integrateTrajectory({
    initialState: [1, 1],
    endTime,
    relativeTolerance: 1e-7,
    absoluteTolerance: 1e-9,
    maxStep: 0.05,
    derivative: (t, state) => {
      const [x, thetaHat] = state;
      const Y = x * x;
      const u = -Y * thetaHat - K * x;
      const d = disturbanceAt(t, d0);
      const xDot = TRUE_THETA * Y + u + d;
      const thetaHatDot = gamma * x * Y - gamma * sigmaVal * thetaHat;
      return [xDot, thetaHatDot];
    },
    stopEvent: (_t, state) => Math.max(Math.abs(state[0]), Math.abs(state[1])) - LIMIT,
  });
}

export function simulateSigmaModCreep(params = DEFAULT_PARAMS) {
  const unmodified = runSigma(params, 0);
  const modified = runSigma(params, params.sigma);
  return { unmodified, modified };
}

function metricsFor(label, result) {
  const { samples, stopped } = result;
  const last = samples[samples.length - 1];
  const halfT = last.time / 2;
  let peakX = 0;
  let tailX = 0;
  let maxHat = 0;
  for (const s of samples) {
    const ax = Math.abs(s.state[0]);
    const ah = Math.abs(s.state[1]);
    if (ax > peakX) peakX = ax;
    if (s.time >= halfT && ax > tailX) tailX = ax;
    if (ah > maxHat) maxHat = ah;
  }
  return {
    label,
    peakX,
    tailX,
    maxHat,
    finalHat: last.state[1],
    finalTilde: Math.abs(TRUE_THETA - last.state[1]),
    stopped,
    endTime: last.time,
  };
}

export function formatSigmaModCreepCsv(params, unmodified, modified) {
  const header = "time_seconds,x_sigma_0,theta_hat_sigma_0,x_sigma_mod,theta_hat_sigma_mod,theta_true,disturbance_d";
  const dt = Math.max(0.1, params.endTime / 1000);
  const lines = [];
  for (let i = 0; ; i++) {
    const t = Math.min(params.endTime, i * dt);
    lines.push([
      t.toFixed(4),
      interpolateAt(unmodified.samples, t, 0),
      interpolateAt(unmodified.samples, t, 1),
      interpolateAt(modified.samples, t, 0),
      interpolateAt(modified.samples, t, 1),
      TRUE_THETA,
      disturbanceAt(t, params.d0),
    ].join(","));
    if (t >= params.endTime) break;
  }
  return [header, ...lines, ""].join("\r\n");
}

export function buildViewModel(params = DEFAULT_PARAMS) {
  const { unmodified, modified } = simulateSigmaModCreep(params);
  const m0 = metricsFor("Unmodified (sigma = 0)", unmodified);
  const m1 = metricsFor(`sigma-mod (sigma = ${params.sigma})`, modified);
  const status =
    `At t = ${params.endTime.toFixed(0)} s (K = ${params.K}, d_0 = ${params.d0}): ` +
    `unmodified theta_hat = ${m0.finalHat.toFixed(3)} (max |theta_hat| = ${m0.maxHat.toFixed(3)}), ` +
    `sigma-mod (sigma = ${params.sigma}) theta_hat = ${m1.finalHat.toFixed(3)} (max |theta_hat| = ${m1.maxHat.toFixed(3)}).`;

  return {
    status,
    tableCaption: "Comparison of unmodified adaptation and sigma-modification. Tail max |x| is measured over the second half of the horizon.",
    tableRows: [m0, m1].map((m) => [
      m.stopped ? `${m.label} (cutoff ${m.endTime.toFixed(1)}s)` : m.label,
      m.peakX.toFixed(4),
      m.tailX.toFixed(4),
      m.maxHat.toFixed(4),
      m.finalHat.toFixed(4),
      m.finalTilde.toFixed(4),
    ]),
    csv: formatSigmaModCreepCsv(params, unmodified, modified),
    csvFilename: "sigma-mod-creep.csv",
    plots: [
      {
        title: "State x(t): unmodified vs. sigma-modification",
        yLabel: "x(t)",
        endTime: params.endTime,
        series: [
          {
            name: "Unmodified (sigma = 0)",
            color: PALETTE.blue,
            points: unmodified.samples.map((s) => ({ t: s.time, y: s.state[0] })),
          },
          {
            name: `sigma-mod (sigma = ${params.sigma})`,
            color: PALETTE.orange,
            points: modified.samples.map((s) => ({ t: s.time, y: s.state[0] })),
          },
        ],
      },
      {
        title: "Parameter estimate theta_hat(t): creep arrested by sigma-modification",
        yLabel: "theta_hat(t)",
        endTime: params.endTime,
        series: [
          {
            name: "Unmodified (sigma = 0)",
            color: PALETTE.blue,
            points: unmodified.samples.map((s) => ({ t: s.time, y: s.state[1] })),
          },
          {
            name: `sigma-mod (sigma = ${params.sigma})`,
            color: PALETTE.orange,
            points: modified.samples.map((s) => ({ t: s.time, y: s.state[1] })),
          },
          {
            name: "True theta = 2",
            color: PALETTE.slate,
            dash: "6 4",
            strokeWidth: 1.8,
            points: [
              { t: 0, y: TRUE_THETA },
              { t: params.endTime, y: TRUE_THETA },
            ],
          },
        ],
      },
    ],
  };
}

if (typeof document !== "undefined") {
  mountSimulation({
    rootId: "sigma-mod-creep-demo",
    initialState: { gamma: DEFAULT_PARAMS.gamma },
    controls: [
      { key: "sigma", label: "Modification gain sigma", type: "range", min: 0.001, max: 0.5, step: 0.001, default: DEFAULT_PARAMS.sigma },
      { key: "K", label: "Feedback gain K", type: "range", min: 1, max: 20, step: 0.5, default: DEFAULT_PARAMS.K },
      { key: "d0", label: "Disturbance bias d_0", type: "range", min: 0, max: 3, step: 0.1, default: DEFAULT_PARAMS.d0 },
      { key: "endTime", label: "Simulation horizon t_f (s)", type: "range", min: 20, max: 400, step: 20, default: DEFAULT_PARAMS.endTime },
    ],
    presets: [
      { label: "Moderate (sigma = 0.05)", values: { sigma: 0.05, K: 5, d0: 1.5, endTime: 200 } },
      { label: "Weak (sigma = 0.005)", values: { sigma: 0.005, K: 5, d0: 1.5, endTime: 200 } },
      { label: "Strong (sigma = 0.25)", values: { sigma: 0.25, K: 5, d0: 1.5, endTime: 200 } },
    ],
    tableColumns: ["Controller", "Peak |x|", "Tail max |x|", "Max |theta_hat|", "Final theta_hat", "Final |theta_tilde|"],
    csvNote: "The CSV samples both trajectories on a uniform grid.",
    run: buildViewModel,
  });
}
