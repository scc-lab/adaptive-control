import { integrateTrajectory } from "../shared/simulation.js";
import { PALETTE } from "../shared/svg.js";
import { mountSimulation } from "../shared/ui.js";

export const DEFAULT_PARAMS = {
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

export function simulateParameterCreep(params = DEFAULT_PARAMS) {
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
      const thetaHatDot = gamma * x * Y;
      return [xDot, thetaHatDot];
    },
    stopEvent: (_t, state) => Math.max(Math.abs(state[0]), Math.abs(state[1])) - LIMIT,
  });
}

function sampleAtFraction(samples, frac) {
  const target = samples[samples.length - 1].time * frac;
  let best = 0;
  for (let i = 1; i < samples.length; i++) {
    if (Math.abs(samples[i].time - target) < Math.abs(samples[best].time - target)) best = i;
  }
  return best;
}

export function summarizeParameterCreep(samples, stopped) {
  const targets = [
    ["Start", 0],
    ["25%", 0.25],
    ["Midpoint", 0.5],
    ["75%", 0.75],
    [stopped ? "Cutoff" : "End", 1],
  ];
  return targets.map(([label, frac]) => {
    const { time, state } = samples[sampleAtFraction(samples, frac)];
    return [
      label,
      time.toFixed(2),
      state[0].toFixed(4),
      state[1].toFixed(4),
      (TRUE_THETA - state[1]).toFixed(4),
    ];
  });
}

export function formatParameterCreepCsv(params, samples) {
  const header = "time_seconds,x,theta_hat,theta_true,theta_tilde,disturbance_d";
  const lines = samples.map(({ time, state }) => [
    time,
    state[0],
    state[1],
    TRUE_THETA,
    TRUE_THETA - state[1],
    disturbanceAt(time, params.d0),
  ].join(","));
  return [header, ...lines, ""].join("\r\n");
}

export function buildViewModel(params = DEFAULT_PARAMS) {
  const { samples, stopped } = simulateParameterCreep(params);
  const last = samples[samples.length - 1];
  let maxAbsHat = 0;
  for (const s of samples) {
    if (Math.abs(s.state[1]) > maxAbsHat) maxAbsHat = Math.abs(s.state[1]);
  }
  const boundD = Math.abs(params.d0) + 3;
  const status =
    `${stopped ? "Stopped early at" : "Completed"} ${last.time.toFixed(1)} s ` +
    `(disturbance bound |d(t)| <= ${boundD.toFixed(1)}). ` +
    `Final theta_hat = ${last.state[1].toFixed(3)} (true theta = 2, max |theta_hat| = ${maxAbsHat.toFixed(3)}), ` +
    `final x = ${last.state[0].toFixed(3)}.`;

  return {
    status,
    tableCaption: "Trajectory snapshots at evenly spaced fractions of the horizon. Values rounded to four decimal places.",
    tableRows: summarizeParameterCreep(samples, stopped),
    csv: formatParameterCreepCsv(params, samples),
    csvFilename: "parameter-creep.csv",
    plots: [
      {
        title: "State x(t) under unmodified adaptation (sigma = 0)",
        yLabel: "x(t)",
        endTime: params.endTime,
        series: [
          {
            name: "x(t)",
            color: PALETTE.blue,
            points: samples.map((s) => ({ t: s.time, y: s.state[0] })),
          },
        ],
      },
      {
        title: "Parameter estimate theta_hat(t) showing parameter creep",
        yLabel: "theta_hat(t)",
        endTime: params.endTime,
        series: [
          {
            name: "theta_hat(t) (sigma = 0)",
            color: PALETTE.blue,
            points: samples.map((s) => ({ t: s.time, y: s.state[1] })),
          },
          {
            name: "True theta = 2",
            color: PALETTE.orange,
            dash: "7 5",
            points: [
              { t: 0, y: TRUE_THETA },
              { t: last.time, y: TRUE_THETA },
            ],
          },
        ],
      },
    ],
  };
}

if (typeof document !== "undefined") {
  mountSimulation({
    rootId: "parameter-creep-demo",
    controls: [
      { key: "K", label: "Feedback gain K", type: "range", min: 0.5, max: 20, step: 0.5, default: DEFAULT_PARAMS.K },
      { key: "gamma", label: "Adaptation gain gamma", type: "range", min: 0.5, max: 10, step: 0.5, default: DEFAULT_PARAMS.gamma },
      { key: "d0", label: "Disturbance bias d_0", type: "range", min: 0, max: 3, step: 0.1, default: DEFAULT_PARAMS.d0 },
      { key: "endTime", label: "Simulation horizon t_f (s)", type: "range", min: 20, max: 400, step: 20, default: DEFAULT_PARAMS.endTime },
    ],
    presets: [
      { label: "Steady creep (K = 5, d_0 = 1.5)", values: { K: 5, gamma: 1, d0: 1.5, endTime: 200 } },
      { label: "Faster creep (gamma = 5)", values: { K: 5, gamma: 5, d0: 1.5, endTime: 200 } },
      { label: "Zero-mean disturbance (d_0 = 0, K = 0.5)", values: { K: 0.5, gamma: 1, d0: 0, endTime: 200 } },
    ],
    tableColumns: ["Snapshot", "Time (s)", "x(t)", "theta_hat(t)", "theta_tilde(t)"],
    csvNote: "The CSV contains all accepted integration steps.",
    run: buildViewModel,
  });
}
