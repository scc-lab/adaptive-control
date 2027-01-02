import { integrateTrajectory } from "../shared/simulation.js";
import { PALETTE } from "../shared/svg.js";
import { mountSimulation } from "../shared/ui.js";

export const DEFAULT_PARAMS = {
  omega: 16.1,
  amp: 1.85,
  gamma: 2,
  sigma: 0,
  endTime: 15,
  logScale: true,
};

const LIMIT = 100;
// For nominal matching gains, Routh-Hurwitz on y_dot=-y+2*eta1, eta1_dot=eta2, eta2_dot=-229*eta1-30*eta2+229*ky*y
// gives characteristic poly s^3 + 31 s^2 + 259 s + 229(1 - 2*ky) -> unstable for ky < -(31*259/229 - 1)/2 = -17.03
const STABILITY_KY = -((31 * 259) / 229 - 1) / 2;

function runPlant(params, unmodeled) {
  const { omega, amp, gamma, sigma, endTime } = params;
  return integrateTrajectory({
    initialState: [0, 0, 0, 0, -1.0, 1.5],
    endTime,
    relativeTolerance: 1e-6,
    absoluteTolerance: 1e-8,
    maxStep: 0.02,
    derivative: (t, state) => {
      const [y, eta1, eta2, ym, ky, kr] = state;
      const r = 0.3 + amp * Math.sin(omega * t);
      const u = ky * y + kr * r;
      const err = y - ym;
      let yDot;
      let eta1Dot;
      let eta2Dot;
      if (unmodeled) {
        yDot = -y + 2 * eta1;
        eta1Dot = eta2;
        eta2Dot = -229 * eta1 - 30 * eta2 + 229 * u;
      } else {
        yDot = -y + 2 * u;
        eta1Dot = 0;
        eta2Dot = 0;
      }
      const ymDot = -3 * ym + 3 * r;
      const kyDot = -gamma * err * y - gamma * sigma * ky;
      const krDot = -gamma * err * r - gamma * sigma * kr;
      return [yDot, eta1Dot, eta2Dot, ymDot, kyDot, krDot];
    },
    stopEvent: (_t, state) =>
      Math.max(Math.abs(state[0]), Math.abs(state[3]), Math.abs(state[4]), Math.abs(state[5])) - LIMIT,
  });
}

export function simulateRohrs(params = DEFAULT_PARAMS) {
  return {
    nominal: runPlant(params, false),
    unmodeled: runPlant(params, true),
  };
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

function metricsFor(label, result) {
  const { samples, stopped } = result;
  let maxErr = 0;
  let minKy = Infinity;
  for (const s of samples) {
    const e = Math.abs(s.state[0] - s.state[3]);
    if (e > maxErr) maxErr = e;
    if (s.state[4] < minKy) minKy = s.state[4];
  }
  const last = samples[samples.length - 1];
  return {
    label,
    endTime: last.time,
    maxErr,
    minKy,
    finalKy: last.state[4],
    finalKr: last.state[5],
    stopped,
  };
}

export function formatRohrsCsv(params, nominal, unmodeled) {
  const header =
    "time_seconds,reference_r,e_abs_nominal,e_abs_unmodeled,ky_nominal,ky_unmodeled,kr_nominal,kr_unmodeled";
  const dt = 0.02;
  const maxT = params.endTime;
  const lines = [];
  for (let i = 0; ; i++) {
    const t = Math.min(maxT, i * dt);
    const r = 0.3 + params.amp * Math.sin(params.omega * t);
    const eNom = Math.abs(interpolateAt(nominal.samples, t, 0) - interpolateAt(nominal.samples, t, 3));
    const kyNom = interpolateAt(nominal.samples, t, 4);
    const krNom = interpolateAt(nominal.samples, t, 5);
    const unmEnd = unmodeled.samples[unmodeled.samples.length - 1].time;
    const eUnm = t <= unmEnd
      ? Math.abs(interpolateAt(unmodeled.samples, t, 0) - interpolateAt(unmodeled.samples, t, 3))
      : "";
    const kyUnm = t <= unmEnd ? interpolateAt(unmodeled.samples, t, 4) : "";
    const krUnm = t <= unmEnd ? interpolateAt(unmodeled.samples, t, 5) : "";
    lines.push([t.toFixed(4), r, eNom, eUnm, kyNom, kyUnm, krNom, krUnm].join(","));
    if (t >= maxT) break;
  }
  return [header, ...lines, ""].join("\r\n");
}

export function buildViewModel(params = DEFAULT_PARAMS) {
  const { nominal, unmodeled } = simulateRohrs(params);
  const mNom = metricsFor("Nominal plant", nominal);
  const mUnm = metricsFor("Unmodeled dynamics", unmodeled);
  const yScale = params.logScale === false ? "linear" : "log";
  const plotEnd = params.endTime;

  const status =
    `omega = ${params.omega.toFixed(1)} rad/s, A = ${params.amp.toFixed(2)}, gamma = ${params.gamma.toFixed(1)}, sigma = ${params.sigma.toFixed(2)}. ` +
    (mUnm.stopped
      ? `Unmodeled-dynamics loop hit cutoff (|state| or |gain| = ${LIMIT}) at t = ${mUnm.endTime.toFixed(2)} s after k_y crossed below ${STABILITY_KY.toFixed(2)}! `
      : `Both loops remained bounded through t = ${mUnm.endTime.toFixed(1)} s (max |e| unmodeled = ${mUnm.maxErr.toFixed(3)}, min k_y = ${mUnm.minKy.toFixed(2)}). `) +
    `Nominal max |e| = ${mNom.maxErr.toExponential(2)}.`;

  return {
    status,
    tableCaption:
      "Comparison of nominal first-order plant and plant with fast second-order unmodeled dynamics. Stability boundary for fixed k_y is approximately -17.03.",
    tableRows: [mNom, mUnm].map((m) => [
      m.stopped ? `${m.label} (cutoff ${m.endTime.toFixed(2)}s)` : m.label,
      m.maxErr.toExponential(2),
      m.minKy.toFixed(3),
      m.finalKy.toFixed(3),
      m.finalKr.toFixed(3),
    ]),
    csv: formatRohrsCsv(params, nominal, unmodeled),
    csvFilename: "rohrs-counterexample.csv",
    plots: [
      {
        title: "Tracking error |y(t) - y_m(t)|",
        yLabel: "|e(t)|",
        yScale,
        logFloor: 1e-4,
        endTime: plotEnd,
        series: [
          {
            name: "Nominal plant",
            color: PALETTE.blue,
            points: nominal.samples.map((s) => ({ t: s.time, y: Math.abs(s.state[0] - s.state[3]) })),
          },
          {
            name: "Unmodeled dynamics",
            color: PALETTE.orange,
            points: unmodeled.samples.map((s) => ({ t: s.time, y: Math.abs(s.state[0] - s.state[3]) })),
          },
        ],
      },
      {
        title: "Feedback gain k_y(t)",
        yLabel: "k_y(t)",
        yScale: "linear",
        endTime: plotEnd,
        series: [
          {
            name: "Nominal plant",
            color: PALETTE.blue,
            points: nominal.samples.map((s) => ({ t: s.time, y: s.state[4] })),
          },
          {
            name: "Unmodeled dynamics",
            color: PALETTE.orange,
            points: unmodeled.samples.map((s) => ({ t: s.time, y: s.state[4] })),
          },
          {
            name: `Stability boundary (k_y = ${STABILITY_KY.toFixed(2)})`,
            color: PALETTE.slate,
            dash: "6 4",
            strokeWidth: 1.8,
            points: [
              { t: 0, y: STABILITY_KY },
              { t: plotEnd, y: STABILITY_KY },
            ],
          },
        ],
      },
    ],
  };
}

if (typeof document !== "undefined") {
  mountSimulation({
    rootId: "rohrs-counterexample-demo",
    controls: [
      { key: "omega", label: "Reference frequency omega (rad/s)", type: "range", min: 1, max: 25, step: 0.1, default: DEFAULT_PARAMS.omega },
      { key: "amp", label: "Sinusoid amplitude A", type: "range", min: 0.2, max: 3.0, step: 0.05, default: DEFAULT_PARAMS.amp },
      { key: "gamma", label: "Adaptation gain gamma", type: "range", min: 0.5, max: 5.0, step: 0.5, default: DEFAULT_PARAMS.gamma },
      { key: "sigma", label: "sigma-mod gain sigma", type: "range", min: 0, max: 1.0, step: 0.05, default: DEFAULT_PARAMS.sigma },
      { key: "endTime", label: "Simulation horizon t_f (s)", type: "range", min: 10, max: 30, step: 5, default: DEFAULT_PARAMS.endTime },
      { key: "logScale", label: "Log scale tracking error", type: "checkbox", default: DEFAULT_PARAMS.logScale },
    ],
    presets: [
      { label: "Rohrs' instability (omega = 16.1, sigma = 0)", values: { omega: 16.1, amp: 1.85, gamma: 2, sigma: 0, endTime: 15, logScale: true } },
      { label: "Low frequency (omega = 2, sigma = 0)", values: { omega: 2, amp: 1.85, gamma: 2, sigma: 0, endTime: 15, logScale: true } },
      { label: "With sigma-mod (sigma = 0.2)", values: { omega: 16.1, amp: 1.85, gamma: 2, sigma: 0.2, endTime: 15, logScale: true } },
    ],
    tableColumns: ["Plant", "Max |e|", "Min k_y", "Final k_y", "Final k_r"],
    csvNote: "The CSV samples tracking error and adaptive gains on a uniform 0.02-second grid.",
    run: buildViewModel,
  });
}
