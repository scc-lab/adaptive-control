import { integrateTrajectory } from "../shared/simulation.js";
import { PALETTE } from "../shared/svg.js";
import { mountSimulation } from "../shared/ui.js";

export const DEFAULT_PARAMS = {
  refType: "sin",
  beta: 1,
  k: 5,
  gamma: 10,
  theta1: 2,
  theta2: -1.5,
  x0: 2,
  thetaHat1_0: -3,
  thetaHat2_0: 4,
  endTime: 15,
};

const LIMIT = 500;

export function referenceAt(t, refType) {
  if (refType === "const") return { xd: 1, xdDot: 0 };
  return { xd: Math.sin(t), xdDot: Math.cos(t) };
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

function runController(params, mode) {
  const { refType, beta, k, gamma, theta1, theta2, x0, thetaHat1_0, thetaHat2_0, endTime } = params;
  return integrateTrajectory({
    initialState: [x0, thetaHat1_0, thetaHat2_0, 0, 0, 0],
    endTime,
    relativeTolerance: 1e-7,
    absoluteTolerance: 1e-9,
    maxStep: 0.05,
    derivative: (t, state) => {
      const [x, th1, th2, yf1, yf2, uf1] = state;
      const { xd, xdDot } = referenceAt(t, refType);
      const e = xd - x;
      const y1 = x * Math.abs(x);
      const y2 = x;
      const uf = uf1 + beta * x - beta * Math.exp(-beta * t) * x0;
      const eps = uf - (yf1 * th1 + yf2 * th2);
      const u = -(y1 * th1 + y2 * th2) + k * e + xdDot;

      const xDot = theta1 * y1 + theta2 * y2 + u;
      const yf1Dot = -beta * yf1 + beta * y1;
      const yf2Dot = -beta * yf2 + beta * y2;
      const uf1Dot = -beta * uf1 + beta * (-u - beta * x);

      let th1Dot = -gamma * y1 * e;
      let th2Dot = -gamma * y2 * e;
      if (mode === "composite") {
        th1Dot += gamma * yf1 * eps;
        th2Dot += gamma * yf2 * eps;
      }
      return [xDot, th1Dot, th2Dot, yf1Dot, yf2Dot, uf1Dot];
    },
    stopEvent: (_t, state) =>
      Math.max(Math.abs(state[0]), Math.abs(state[1]), Math.abs(state[2])) - LIMIT,
  });
}

export function simulateCompositeAdaptive(params = DEFAULT_PARAMS) {
  const traditional = runController(params, "traditional");
  const composite = runController(params, "composite");
  return { traditional, composite };
}

function metricsFor(label, result, params) {
  const { samples, stopped } = result;
  let peakE = 0;
  for (const s of samples) {
    const { xd } = referenceAt(s.time, params.refType);
    const e = Math.abs(xd - s.state[0]);
    if (e > peakE) peakE = e;
  }
  const last = samples[samples.length - 1];
  const { xd } = referenceAt(last.time, params.refType);
  const finalE = Math.abs(xd - last.state[0]);
  const e1 = Math.abs(params.theta1 - last.state[1]);
  const e2 = Math.abs(params.theta2 - last.state[2]);
  const norm = Math.hypot(e1, e2);
  return { label, peakE, finalE, e1, e2, norm, stopped, endTime: last.time };
}

export function formatCompositeCsv(params, traditional, composite) {
  const header =
    "time_seconds,x_desired,x_traditional,x_composite,theta1_hat_traditional,theta2_hat_traditional,theta1_hat_composite,theta2_hat_composite,theta1_true,theta2_true";
  const dt = 0.05;
  const maxT = params.endTime;
  const lines = [];
  for (let i = 0; ; i++) {
    const t = Math.min(maxT, i * dt);
    const { xd } = referenceAt(t, params.refType);
    lines.push(
      [
        t.toFixed(4),
        xd,
        interpolateAt(traditional.samples, t, 0),
        interpolateAt(composite.samples, t, 0),
        interpolateAt(traditional.samples, t, 1),
        interpolateAt(traditional.samples, t, 2),
        interpolateAt(composite.samples, t, 1),
        interpolateAt(composite.samples, t, 2),
        params.theta1,
        params.theta2,
      ].join(",")
    );
    if (t >= maxT) break;
  }
  return [header, ...lines, ""].join("\r\n");
}

export function buildViewModel(params = DEFAULT_PARAMS) {
  const { traditional, composite } = simulateCompositeAdaptive(params);
  const mTrad = metricsFor("Traditional", traditional, params);
  const mComp = metricsFor("Composite", composite, params);

  const desiredPoints = [];
  const dt = 0.05;
  for (let i = 0; ; i++) {
    const t = Math.min(params.endTime, i * dt);
    desiredPoints.push({ t, y: referenceAt(t, params.refType).xd });
    if (t >= params.endTime) break;
  }

  const refLabel = params.refType === "const" ? "x_d = 1" : "x_d = sin(t)";
  const status =
    `Reference ${refLabel}, true theta = [${params.theta1.toFixed(1)}, ${params.theta2.toFixed(1)}], ` +
    `x(0) = ${params.x0.toFixed(1)}, theta_hat(0) = [${params.thetaHat1_0.toFixed(1)}, ${params.thetaHat2_0.toFixed(1)}]. ` +
    `Final ||theta_tilde||: traditional = ${mTrad.norm.toFixed(4)}, composite = ${mComp.norm.toFixed(4)}. ` +
    `Peak |e|: traditional = ${mTrad.peakE.toFixed(4)}, composite = ${mComp.peakE.toFixed(4)}.`;

  return {
    status,
    tableCaption: "Comparison of traditional gradient and composite adaptive controllers. Values rounded to four decimal places.",
    tableRows: [mTrad, mComp].map((m) => [
      m.stopped ? `${m.label} (cutoff ${m.endTime.toFixed(1)}s)` : m.label,
      m.peakE.toFixed(4),
      m.finalE.toFixed(4),
      m.e1.toFixed(4),
      m.e2.toFixed(4),
      m.norm.toFixed(4),
    ]),
    csv: formatCompositeCsv(params, traditional, composite),
    csvFilename: "composite-adaptive-control.csv",
    plots: [
      {
        title: "State tracking",
        yLabel: "x(t)",
        endTime: params.endTime,
        series: [
          {
            name: "Traditional x(t)",
            color: PALETTE.blue,
            points: traditional.samples.map((s) => ({ t: s.time, y: s.state[0] })),
          },
          {
            name: "Composite x(t)",
            color: PALETTE.orange,
            points: composite.samples.map((s) => ({ t: s.time, y: s.state[0] })),
          },
          {
            name: `Desired ${refLabel}`,
            color: PALETTE.slate,
            dash: "6 4",
            strokeWidth: 1.8,
            points: desiredPoints,
          },
        ],
      },
      {
        title: "Parameter estimate theta_hat_1",
        yLabel: "theta_hat_1",
        endTime: params.endTime,
        series: [
          {
            name: "Traditional",
            color: PALETTE.blue,
            points: traditional.samples.map((s) => ({ t: s.time, y: s.state[1] })),
          },
          {
            name: "Composite",
            color: PALETTE.orange,
            points: composite.samples.map((s) => ({ t: s.time, y: s.state[1] })),
          },
          {
            name: `True theta_1 = ${params.theta1.toFixed(1)}`,
            color: PALETTE.slate,
            dash: "6 4",
            strokeWidth: 1.8,
            points: [
              { t: 0, y: params.theta1 },
              { t: params.endTime, y: params.theta1 },
            ],
          },
        ],
      },
      {
        title: "Parameter estimate theta_hat_2",
        yLabel: "theta_hat_2",
        endTime: params.endTime,
        series: [
          {
            name: "Traditional",
            color: PALETTE.blue,
            points: traditional.samples.map((s) => ({ t: s.time, y: s.state[2] })),
          },
          {
            name: "Composite",
            color: PALETTE.orange,
            points: composite.samples.map((s) => ({ t: s.time, y: s.state[2] })),
          },
          {
            name: `True theta_2 = ${params.theta2.toFixed(1)}`,
            color: PALETTE.slate,
            dash: "6 4",
            strokeWidth: 1.8,
            points: [
              { t: 0, y: params.theta2 },
              { t: params.endTime, y: params.theta2 },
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
    rootId: "composite-adaptive-demo",
    initialState: {
      theta1: DEFAULT_PARAMS.theta1,
      theta2: DEFAULT_PARAMS.theta2,
      thetaHat1_0: DEFAULT_PARAMS.thetaHat1_0,
      thetaHat2_0: DEFAULT_PARAMS.thetaHat2_0,
    },
    controls: [
      {
        key: "refType",
        label: "Reference trajectory",
        type: "select",
        default: DEFAULT_PARAMS.refType,
        options: [
          { value: "sin", label: "Sinusoid: x_d(t) = sin(t)" },
          { value: "const", label: "Constant: x_d(t) = 1" },
        ],
      },
      { key: "beta", label: "Filter bandwidth beta", type: "range", min: 0.2, max: 5, step: 0.1, default: DEFAULT_PARAMS.beta },
      { key: "k", label: "Feedback gain k", type: "range", min: 0.5, max: 20, step: 0.5, default: DEFAULT_PARAMS.k },
      { key: "gamma", label: "Adaptation gain gamma", type: "range", min: 1, max: 50, step: 1, default: DEFAULT_PARAMS.gamma },
      { key: "x0", label: "Initial state x(0)", type: "range", min: -5, max: 5, step: 0.5, default: DEFAULT_PARAMS.x0 },
    ],
    presets: [
      {
        label: "Sinusoid (x_d = sin t)",
        values: { ...DEFAULT_PARAMS },
      },
      {
        label: "Constant (x_d = 1)",
        values: { ...DEFAULT_PARAMS, refType: "const" },
      },
      {
        label: "Faster filter & gain (beta = 3, gamma = 25)",
        values: { ...DEFAULT_PARAMS, beta: 3, gamma: 25 },
      },
    ],
    randomize: {
      label: "Randomize (theta, x0, theta_hat0)",
      generate: () => ({
        theta1: round1(-5 + 10 * Math.random()),
        theta2: round1(-5 + 10 * Math.random()),
        x0: round1(-5 + 10 * Math.random()),
        thetaHat1_0: round1(-10 + 20 * Math.random()),
        thetaHat2_0: round1(-10 + 20 * Math.random()),
      }),
    },
    tableColumns: ["Controller", "Peak |e|", "Final |e|", "Final |theta_tilde_1|", "Final |theta_tilde_2|", "Final ||theta_tilde||"],
    csvNote: "The CSV samples both trajectories on a uniform 0.05-second grid.",
    run: buildViewModel,
  });
}
