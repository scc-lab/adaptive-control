import { integrateTrajectory } from "../shared/simulation.js";
import { PALETTE } from "../shared/svg.js";
import { mountSimulation } from "../shared/ui.js";

export const K_VALUES = [1, 5, 20, 200];
const K_COLORS = [PALETTE.blue, PALETTE.orange, PALETTE.green, PALETTE.purple];
const TRUE_THETA = 2;
const GAMMA = 1;
const LIMIT = 500;

export const DEFAULT_PARAMS = {
  sigma: 0.05,
  d0: 0,
  endTime: 20,
};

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

function runForK(K, params) {
  const { sigma, d0, endTime } = params;
  return integrateTrajectory({
    initialState: [1, 1],
    endTime,
    relativeTolerance: 1e-6,
    absoluteTolerance: 1e-8,
    maxStep: 0.05,
    derivative: (t, state) => {
      const [x, thetaHat] = state;
      const Y = x * x;
      const u = -Y * thetaHat - K * x;
      const d = disturbanceAt(t, d0);
      const xDot = TRUE_THETA * Y + u + d;
      const thetaHatDot = GAMMA * x * Y - GAMMA * sigma * thetaHat;
      return [xDot, thetaHatDot];
    },
    stopEvent: (_t, state) => Math.max(Math.abs(state[0]), Math.abs(state[1])) - LIMIT,
  });
}

export function simulateSigmaModGain(params = DEFAULT_PARAMS) {
  return K_VALUES.map((K) => ({
    K,
    result: runForK(K, params),
  }));
}

export function formatSigmaModGainCsv(params, runs) {
  const header = [
    "time_seconds",
    ...K_VALUES.flatMap((K) => [`x_K${K}`, `theta_hat_K${K}`, `abs_theta_tilde_K${K}`]),
  ].join(",");
  const dt = Math.max(0.05, params.endTime / 600);
  const lines = [];
  for (let i = 0; ; i++) {
    const t = Math.min(params.endTime, i * dt);
    const cols = [t.toFixed(4)];
    for (const run of runs) {
      const x = interpolateAt(run.result.samples, t, 0);
      const th = interpolateAt(run.result.samples, t, 1);
      cols.push(x, th, Math.abs(TRUE_THETA - th));
    }
    lines.push(cols.join(","));
    if (t >= params.endTime) break;
  }
  return [header, ...lines, ""].join("\r\n");
}

export function buildViewModel(params = DEFAULT_PARAMS) {
  const runs = simulateSigmaModGain(params);
  const rows = runs.map(({ K, result }) => {
    const { samples, stopped } = result;
    const last = samples[samples.length - 1];
    const halfT = last.time / 2;
    let tailX = 0;
    for (const s of samples) {
      if (s.time >= halfT && Math.abs(s.state[0]) > tailX) tailX = Math.abs(s.state[0]);
    }
    return {
      K,
      tailX,
      finalHat: last.state[1],
      finalTilde: Math.abs(TRUE_THETA - last.state[1]),
      stopped,
      endTime: last.time,
    };
  });

  const status =
    `sigma = ${params.sigma}, d_0 = ${params.d0}, t_f = ${params.endTime} s. ` +
    `Tail max |x| shrinks from ${rows[0].tailX.toFixed(4)} (K = 1) to ${rows[rows.length - 1].tailX.toFixed(4)} (K = 200), ` +
    `while final |theta_tilde| changes from ${rows[0].finalTilde.toFixed(4)} (K = 1) to ${rows[rows.length - 1].finalTilde.toFixed(4)} (K = 200).`;

  return {
    status,
    tableCaption: "Steady-state tail max |x| (second half of horizon) and final parameter error across feedback gains K.",
    tableRows: rows.map((r) => [
      r.stopped ? `K = ${r.K} (cutoff ${r.endTime.toFixed(1)}s)` : `K = ${r.K}`,
      r.tailX.toFixed(5),
      r.finalHat.toFixed(4),
      r.finalTilde.toFixed(4),
    ]),
    csv: formatSigmaModGainCsv(params, runs),
    csvFilename: "sigma-mod-gain-sweep.csv",
    plots: [
      {
        title: "State x(t) for K in {1, 5, 20, 200}",
        yLabel: "x(t)",
        endTime: params.endTime,
        series: runs.map(({ K, result }, i) => ({
          name: `K = ${K}`,
          color: K_COLORS[i],
          points: result.samples.map((s) => ({ t: s.time, y: s.state[0] })),
        })),
      },
      {
        title: "Parameter estimate theta_hat(t) for K in {1, 5, 20, 200}",
        yLabel: "theta_hat(t)",
        endTime: params.endTime,
        series: [
          ...runs.map(({ K, result }, i) => ({
            name: `K = ${K}`,
            color: K_COLORS[i],
            points: result.samples.map((s) => ({ t: s.time, y: s.state[1] })),
          })),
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
      {
        title: "Parameter estimation error |theta_tilde(t)| = |2 - theta_hat(t)|",
        yLabel: "|theta_tilde(t)|",
        endTime: params.endTime,
        series: runs.map(({ K, result }, i) => ({
          name: `K = ${K}`,
          color: K_COLORS[i],
          points: result.samples.map((s) => ({ t: s.time, y: Math.abs(TRUE_THETA - s.state[1]) })),
        })),
      },
    ],
  };
}

if (typeof document !== "undefined") {
  mountSimulation({
    rootId: "sigma-mod-gain-demo",
    controls: [
      { key: "sigma", label: "Modification gain sigma", type: "range", min: 0.0001, max: 0.5, step: 0.0001, default: DEFAULT_PARAMS.sigma },
      { key: "d0", label: "Disturbance bias d_0", type: "range", min: 0, max: 2, step: 0.1, default: DEFAULT_PARAMS.d0 },
      { key: "endTime", label: "Simulation horizon t_f (s)", type: "range", min: 10, max: 60, step: 5, default: DEFAULT_PARAMS.endTime },
    ],
    presets: [
      { label: "Clear sigma-leakage (sigma = 0.05, d_0 = 0)", values: { sigma: 0.05, d0: 0, endTime: 20 } },
      { label: "MATLAB values (sigma = 0.0001, d_0 = 0)", values: { sigma: 0.0001, d0: 0, endTime: 20 } },
      { label: "Biased disturbance (sigma = 0.05, d_0 = 1)", values: { sigma: 0.05, d0: 1, endTime: 20 } },
    ],
    tableColumns: ["Gain", "Tail max |x|", "Final theta_hat", "Final |theta_tilde|"],
    csvNote: "The CSV samples all four gain runs on a uniform grid.",
    run: buildViewModel,
  });
}
