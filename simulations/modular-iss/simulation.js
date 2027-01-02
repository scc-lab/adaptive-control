import { integrateTrajectory } from "../shared/simulation.js";
import { PALETTE } from "../shared/svg.js";
import { mountSimulation } from "../shared/ui.js";

export const DEFAULT_PARAMS = {
  theta: 2,
  thetaHat0: -1,
  gamma: 5,
  beta: 2,
  km: 5,
  logScale: true,
  x1_0: 1.2,
  x2_0: -0.5,
  betaMem: 0.2,
  endTime: 15,
};

const LIMIT = 500;

function computeEta(s) {
  const [x1, x2, thetaHat] = s;
  const Y = x1 * x1;
  const x2d = -x1 - Y * thetaHat - 0.5 * x1 * Y * Y;
  return x2 - x2d;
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

function runIdentifier(params, mode) {
  const { theta, thetaHat0, gamma, beta, km, x1_0, x2_0, betaMem, endTime } = params;
  return integrateTrajectory({
    initialState: [x1_0, x2_0, thetaHat0, 0, 0, 0, 0],
    endTime,
    relativeTolerance: 1e-6,
    absoluteTolerance: 1e-8,
    maxStep: 0.02,
    maxSteps: 250000,
    derivative: (t, state) => {
      const [x1, x2, thetaHat, yf, wf1, scrY, scrU] = state;
      const Y = x1 * x1;
      const Yp = 2 * x1;
      const x2d = -x1 - Y * thetaHat - 0.5 * x1 * Y * Y;
      const eta = x2 - x2d;
      const g = 1 + Yp * thetaHat + 0.5 * Y * Y + x1 * Y * Yp;
      const u =
        -eta -
        x1 -
        g * (eta - x1 - 0.5 * x1 * Y * Y) -
        0.5 * eta * Y * Y -
        0.5 * eta * g * g * Y * Y;

      const wf = wf1 + beta * x1 - beta * Math.exp(-beta * t) * x1_0;
      const eps = wf - yf * thetaHat;

      let thetaHatDot = 0;
      if (mode === "iir") {
        thetaHatDot = gamma * (yf / (1 + yf * yf)) * eps;
      } else if (mode === "mre") {
        thetaHatDot =
          gamma * (yf / (1 + yf * yf)) * eps +
          km * gamma * ((scrU - scrY * thetaHat) / (1 + scrY * scrY));
      }

      const x1Dot = theta * Y + x2;
      const x2Dot = u;
      const yfDot = -beta * yf + beta * Y;
      const wf1Dot = -beta * wf1 + beta * (-x2 - beta * x1);
      const w = Math.exp(-betaMem * t);
      const scrYDot = w * yf * yf;
      const scrUDot = w * yf * wf;
      return [x1Dot, x2Dot, thetaHatDot, yfDot, wf1Dot, scrYDot, scrUDot];
    },
    stopEvent: (_t, state) =>
      Math.max(Math.abs(state[0]), Math.abs(state[1]), Math.abs(state[2])) - LIMIT,
  });
}

export function simulateModularIss(params = DEFAULT_PARAMS) {
  return {
    off: runIdentifier(params, "off"),
    iir: runIdentifier(params, "iir"),
    mre: runIdentifier(params, "mre"),
  };
}

function metricsFor(label, result, params) {
  const { samples, stopped } = result;
  const last = samples[samples.length - 1];
  let maxX1 = 0;
  for (const s of samples) {
    if (Math.abs(s.state[0]) > maxX1) maxX1 = Math.abs(s.state[0]);
  }
  return {
    label,
    maxX1,
    finalX1: Math.abs(last.state[0]),
    finalEta: Math.abs(computeEta(last.state)),
    finalTilde: Math.abs(params.theta - last.state[2]),
    stopped,
    endTime: last.time,
  };
}

export function formatModularIssCsv(params, runs) {
  const header =
    "time_seconds,x1_off,x1_iir,x1_mre,eta_off,eta_iir,eta_mre,theta_tilde_off,theta_tilde_iir,theta_tilde_mre";
  const dt = 0.05;
  const lines = [];
  for (let i = 0; ; i++) {
    const t = Math.min(params.endTime, i * dt);
    const sOff = [0, 1, 2].map((k) => interpolateAt(runs.off.samples, t, k));
    const sIir = [0, 1, 2].map((k) => interpolateAt(runs.iir.samples, t, k));
    const sMre = [0, 1, 2].map((k) => interpolateAt(runs.mre.samples, t, k));
    lines.push([
      t.toFixed(4),
      sOff[0],
      sIir[0],
      sMre[0],
      computeEta(sOff),
      computeEta(sIir),
      computeEta(sMre),
      Math.abs(params.theta - sOff[2]),
      Math.abs(params.theta - sIir[2]),
      Math.abs(params.theta - sMre[2]),
    ].join(","));
    if (t >= params.endTime) break;
  }
  return [header, ...lines, ""].join("\r\n");
}

export function buildViewModel(params = DEFAULT_PARAMS) {
  const runs = simulateModularIss(params);
  const mOff = metricsFor("Adaptation OFF", runs.off, params);
  const mIir = metricsFor("IIR gradient", runs.iir, params);
  const mMre = metricsFor("IIR + MRE", runs.mre, params);
  const yScale = params.logScale === false ? "linear" : "log";

  const status =
    `theta = ${params.theta.toFixed(1)}, theta_hat(0) = ${params.thetaHat0.toFixed(1)}. ` +
    `Final |x_1|: OFF = ${mOff.finalX1.toExponential(2)}, IIR = ${mIir.finalX1.toExponential(2)}, MRE = ${mMre.finalX1.toExponential(2)}. ` +
    `Final |theta_tilde|: IIR = ${mIir.finalTilde.toExponential(2)}, MRE = ${mMre.finalTilde.toExponential(2)}.`;

  return {
    status,
    tableCaption:
      "Same ISS backstepping controller paired with three independent identifier modules.",
    tableRows: [mOff, mIir, mMre].map((m) => [
      m.stopped ? `${m.label} (cutoff ${m.endTime.toFixed(1)}s)` : m.label,
      m.maxX1.toFixed(3),
      m.finalX1.toExponential(2),
      m.finalEta.toExponential(2),
      m.finalTilde.toExponential(2),
    ]),
    csv: formatModularIssCsv(params, runs),
    csvFilename: "modular-iss-backstepping.csv",
    plots: [
      {
        title: "State error |x_1(t)|",
        yLabel: "|x_1(t)|",
        yScale,
        logFloor: 1e-6,
        endTime: params.endTime,
        series: [
          {
            name: "Adaptation OFF (ISS)",
            color: PALETTE.blue,
            points: runs.off.samples.map((s) => ({ t: s.time, y: Math.abs(s.state[0]) })),
          },
          {
            name: "IIR gradient",
            color: PALETTE.orange,
            points: runs.iir.samples.map((s) => ({ t: s.time, y: Math.abs(s.state[0]) })),
          },
          {
            name: "IIR + MRE",
            color: PALETTE.green,
            points: runs.mre.samples.map((s) => ({ t: s.time, y: Math.abs(s.state[0]) })),
          },
        ],
      },
      {
        title: "Virtual control error |eta(t)|",
        yLabel: "|eta(t)|",
        yScale,
        logFloor: 1e-6,
        endTime: params.endTime,
        series: [
          {
            name: "Adaptation OFF (ISS)",
            color: PALETTE.blue,
            points: runs.off.samples.map((s) => ({ t: s.time, y: Math.abs(computeEta(s.state)) })),
          },
          {
            name: "IIR gradient",
            color: PALETTE.orange,
            points: runs.iir.samples.map((s) => ({ t: s.time, y: Math.abs(computeEta(s.state)) })),
          },
          {
            name: "IIR + MRE",
            color: PALETTE.green,
            points: runs.mre.samples.map((s) => ({ t: s.time, y: Math.abs(computeEta(s.state)) })),
          },
        ],
      },
      {
        title: "Parameter estimation error |theta_tilde(t)|",
        yLabel: "|theta_tilde(t)|",
        yScale,
        logFloor: 1e-6,
        endTime: params.endTime,
        series: [
          {
            name: "Adaptation OFF (ISS)",
            color: PALETTE.blue,
            points: runs.off.samples.map((s) => ({ t: s.time, y: Math.abs(params.theta - s.state[2]) })),
          },
          {
            name: "IIR gradient",
            color: PALETTE.orange,
            points: runs.iir.samples.map((s) => ({ t: s.time, y: Math.abs(params.theta - s.state[2]) })),
          },
          {
            name: "IIR + MRE",
            color: PALETTE.green,
            points: runs.mre.samples.map((s) => ({ t: s.time, y: Math.abs(params.theta - s.state[2]) })),
          },
        ],
      },
    ],
  };
}

if (typeof document !== "undefined") {
  mountSimulation({
    rootId: "modular-iss-demo",
    initialState: {
      x1_0: DEFAULT_PARAMS.x1_0,
      x2_0: DEFAULT_PARAMS.x2_0,
      betaMem: DEFAULT_PARAMS.betaMem,
      endTime: DEFAULT_PARAMS.endTime,
    },
    controls: [
      { key: "theta", label: "True parameter theta", type: "range", min: -3, max: 3, step: 0.2, default: DEFAULT_PARAMS.theta },
      { key: "thetaHat0", label: "Initial estimate theta_hat(0)", type: "range", min: -3, max: 3, step: 0.2, default: DEFAULT_PARAMS.thetaHat0 },
      { key: "gamma", label: "Adaptation gain gamma", type: "range", min: 0.5, max: 15, step: 0.5, default: DEFAULT_PARAMS.gamma },
      { key: "beta", label: "IIR bandwidth beta", type: "range", min: 0.5, max: 5, step: 0.5, default: DEFAULT_PARAMS.beta },
      { key: "km", label: "MRE gain k_m", type: "range", min: 0, max: 15, step: 0.5, default: DEFAULT_PARAMS.km },
      { key: "logScale", label: "Log scale y-axis", type: "checkbox", default: DEFAULT_PARAMS.logScale },
    ],
    presets: [
      { label: "Default mismatch (theta = 2, hat = -1)", values: { ...DEFAULT_PARAMS } },
      { label: "Larger mismatch (theta = 3, hat = -2)", values: { ...DEFAULT_PARAMS, theta: 3, thetaHat0: -2 } },
      { label: "Fast filter & learning", values: { ...DEFAULT_PARAMS, beta: 4, gamma: 10, km: 10 } },
    ],
    tableColumns: ["Identifier", "Peak |x_1|", "Final |x_1|", "Final |eta|", "Final |theta_tilde|"],
    csvNote: "The CSV samples state, virtual control, and parameter errors on a uniform 0.05-second grid.",
    run: buildViewModel,
  });
}
