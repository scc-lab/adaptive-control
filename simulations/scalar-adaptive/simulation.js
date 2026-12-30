import { integrateTrajectory } from "../shared/simulation.js";
import { PALETTE } from "../shared/svg.js";
import { mountSimulation } from "../shared/ui.js";

export const DEFAULT_PARAMS = {
  theta: 3,
  x0: 2,
  thetaHat0: -2,
  k: 1,
  endTime: 5,
};

const LIMIT = 1000;

export function simulateScalarAdaptive(params = DEFAULT_PARAMS) {
  const { theta, x0, thetaHat0, k, endTime } = params;
  const result = integrateTrajectory({
    initialState: [x0, thetaHat0],
    endTime,
    relativeTolerance: 1e-8,
    absoluteTolerance: 1e-10,
    maxStep: 0.02,
    derivative: (_t, state) => {
      const [x, thetaHat] = state;
      const u = -(thetaHat + k) * x;
      const xDot = theta * x + u;
      const thetaHatDot = x * x;
      return [xDot, thetaHatDot];
    },
    stopEvent: (_t, state) => Math.max(Math.abs(state[0]), Math.abs(state[1])) - LIMIT,
  });
  return result;
}

export function summarizeScalarAdaptive(params, samples, stopped) {
  const { theta, k } = params;
  const last = samples.length - 1;
  const peakIdx = samples.reduce(
    (best, s, i) => (Math.abs(s.state[0]) > Math.abs(samples[best].state[0]) ? i : best),
    0
  );
  const indices = [...new Set([0, peakIdx, last])].sort((a, b) => a - b);
  return indices.map((idx) => {
    const events = [];
    if (idx === 0) events.push("Start");
    if (idx === peakIdx) events.push("Peak |x|");
    if (idx === last) events.push(stopped ? "Cutoff" : "End");
    const { time, state } = samples[idx];
    const [x, thetaHat] = state;
    const u = -(thetaHat + k) * x;
    return [
      events.join("; "),
      time.toFixed(4),
      x.toFixed(6),
      thetaHat.toFixed(6),
      (theta - thetaHat).toFixed(6),
      u.toFixed(6),
    ];
  });
}

export function formatScalarAdaptiveCsv(params, samples) {
  const { theta, k } = params;
  const header = "time_seconds,x,theta_hat,theta_true,theta_tilde,control_u";
  const lines = samples.map(({ time, state }) => {
    const [x, thetaHat] = state;
    const u = -(thetaHat + k) * x;
    return [time, x, thetaHat, theta, theta - thetaHat, u].join(",");
  });
  return [header, ...lines, ""].join("\r\n");
}

export function buildViewModel(params = DEFAULT_PARAMS) {
  const { samples, stopped } = simulateScalarAdaptive(params);
  const last = samples[samples.length - 1];
  const finalX = last.state[0];
  const finalHat = last.state[1];
  const thetaInf =
    params.theta -
    params.k +
    Math.sqrt(Math.pow(params.theta - params.k - params.thetaHat0, 2) + params.x0 * params.x0);
  const status =
    `${stopped ? "Stopped early at" : "Completed"} ${last.time.toFixed(2)} s. ` +
    `Final x = ${finalX.toFixed(4)}, final theta_hat = ${finalHat.toFixed(4)} ` +
    `(true theta = ${params.theta.toFixed(2)}, theoretical limit theta_hat_inf = ${thetaInf.toFixed(4)}, ` +
    `final theta_tilde = ${(params.theta - finalHat).toFixed(4)}).`;

  return {
    status,
    tableCaption: "Start, peak |x|, and end of the simulation. Values are rounded to six decimal places.",
    tableRows: summarizeScalarAdaptive(params, samples, stopped),
    csv: formatScalarAdaptiveCsv(params, samples),
    csvFilename: "scalar-adaptive-control.csv",
    plots: [
      {
        title: "Plant state x(t)",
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
        title: "Parameter estimate",
        yLabel: "Parameter value",
        endTime: params.endTime,
        series: [
          {
            name: "theta_hat(t)",
            color: PALETTE.blue,
            points: samples.map((s) => ({ t: s.time, y: s.state[1] })),
          },
          {
            name: `true theta = ${params.theta.toFixed(1)}`,
            color: PALETTE.orange,
            dash: "7 5",
            points: [
              { t: 0, y: params.theta },
              { t: last.time, y: params.theta },
            ],
          },
        ],
      },
    ],
  };
}

function round1(val) {
  return Math.round(val * 10) / 10;
}

if (typeof document !== "undefined") {
  mountSimulation({
    rootId: "scalar-adaptive-demo",
    controls: [
      { key: "theta", label: "True parameter theta", type: "range", min: -5, max: 5, step: 0.1, default: DEFAULT_PARAMS.theta },
      { key: "x0", label: "Initial state x(0)", type: "range", min: -5, max: 5, step: 0.1, default: DEFAULT_PARAMS.x0 },
      { key: "thetaHat0", label: "Initial estimate theta_hat(0)", type: "range", min: -10, max: 10, step: 0.1, default: DEFAULT_PARAMS.thetaHat0 },
      { key: "k", label: "Feedback gain k", type: "range", min: 0.2, max: 5, step: 0.1, default: DEFAULT_PARAMS.k },
      { key: "endTime", label: "Simulation horizon t_f (s)", type: "range", min: 2, max: 20, step: 1, default: DEFAULT_PARAMS.endTime },
    ],
    presets: [
      { label: "Underestimated theta (overshoot)", values: { theta: 3, x0: 2, thetaHat0: -2, k: 1, endTime: 5 } },
      { label: "Overestimated theta (fast decay)", values: { theta: 1, x0: 3, thetaHat0: 4, k: 1, endTime: 5 } },
      { label: "Small initial state", values: { theta: 4, x0: 0.5, thetaHat0: 0, k: 1, endTime: 5 } },
    ],
    randomize: {
      label: "Randomize (theta, x0, theta_hat0)",
      generate: () => ({
        theta: round1(-5 + 10 * Math.random()),
        x0: round1(-5 + 10 * Math.random()),
        thetaHat0: round1(-10 + 20 * Math.random()),
      }),
    },
    tableColumns: ["Event", "Time (s)", "x(t)", "theta_hat(t)", "theta_tilde(t)", "u(t)"],
    csvNote: "The CSV contains all accepted integration steps.",
    run: buildViewModel,
  });
}
