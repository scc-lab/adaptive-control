import { integrateTrajectory } from "../shared/simulation.js";
import { PALETTE } from "../shared/svg.js";
import { mountSimulation } from "../shared/ui.js";

export const DEFAULT_PARAMS = {
  refType: "sin",
  betaForget: 0.3,
  gamma0: 20,
  gammaMax: 100,
  normalize: true,
  betaFilt: 1,
  k: 5,
  theta1: 2,
  theta2: -1.5,
  x0: 2,
  thetaHat1_0: -3,
  thetaHat2_0: 4,
  endTime: 20,
};

const LIMIT = 500;

export function sym2x2Eigenvalues(a, b, d) {
  const halfTrace = 0.5 * (a + d);
  const diff = 0.5 * (a - d);
  const disc = Math.sqrt(diff * diff + b * b);
  return [halfTrace - disc, halfTrace + disc];
}

export function frobeniusNorm(g11, g12, g22) {
  return Math.sqrt(g11 * g11 + 2 * g12 * g12 + g22 * g22);
}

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

function runCompositeGradient(params) {
  const { refType, betaFilt, k, gamma0, normalize, theta1, theta2, x0, thetaHat1_0, thetaHat2_0, endTime } = params;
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
      const uf = uf1 + betaFilt * x - betaFilt * Math.exp(-betaFilt * t) * x0;
      const eps = uf - (yf1 * th1 + yf2 * th2);
      const u = -(y1 * th1 + y2 * th2) + k * e + xdDot;

      const xDot = theta1 * y1 + theta2 * y2 + u;
      const denom = normalize ? 1 + yf1 * yf1 + yf2 * yf2 : 1;
      const th1Dot = -gamma0 * y1 * e + gamma0 * (yf1 / denom) * eps;
      const th2Dot = -gamma0 * y2 * e + gamma0 * (yf2 / denom) * eps;
      const yf1Dot = -betaFilt * yf1 + betaFilt * y1;
      const yf2Dot = -betaFilt * yf2 + betaFilt * y2;
      const uf1Dot = -betaFilt * uf1 + betaFilt * (-u - betaFilt * x);
      return [xDot, th1Dot, th2Dot, yf1Dot, yf2Dot, uf1Dot];
    },
    stopEvent: (_t, state) =>
      Math.max(Math.abs(state[0]), Math.abs(state[1]), Math.abs(state[2])) - LIMIT,
  });
}

function runRls(params) {
  const {
    refType,
    betaForget,
    betaFilt,
    k,
    gamma0,
    gammaMax,
    normalize,
    theta1,
    theta2,
    x0,
    thetaHat1_0,
    thetaHat2_0,
    endTime,
  } = params;
  const maxSq = gammaMax * gammaMax;
  const epsP = 0.05 * maxSq;

  return integrateTrajectory({
    initialState: [x0, thetaHat1_0, thetaHat2_0, 0, 0, 0, gamma0, 0, gamma0],
    endTime,
    relativeTolerance: 1e-7,
    absoluteTolerance: 1e-9,
    maxStep: 0.05,
    derivative: (t, state) => {
      const [x, th1, th2, yf1, yf2, uf1, g11, g12, g22] = state;
      const { xd, xdDot } = referenceAt(t, refType);
      const e = xd - x;
      const y1 = x * Math.abs(x);
      const y2 = x;
      const uf = uf1 + betaFilt * x - betaFilt * Math.exp(-betaFilt * t) * x0;
      const eps = uf - (yf1 * th1 + yf2 * th2);
      const u = -(y1 * th1 + y2 * th2) + k * e + xdDot;

      const xDot = theta1 * y1 + theta2 * y2 + u;
      const denom = normalize ? 1 + yf1 * yf1 + yf2 * yf2 : 1;
      const v1 = -y1 * e + (yf1 / denom) * eps;
      const v2 = -y2 * e + (yf2 / denom) * eps;
      const th1Dot = g11 * v1 + g12 * v2;
      const th2Dot = g12 * v1 + g22 * v2;

      const gy1 = g11 * yf1 + g12 * yf2;
      const gy2 = g12 * yf1 + g22 * yf2;
      let dg11 = betaForget * g11 - (gy1 * gy1) / denom;
      let dg12 = betaForget * g12 - (gy1 * gy2) / denom;
      let dg22 = betaForget * g22 - (gy2 * gy2) / denom;

      // Smooth Frobenius projection onto ||Gamma||_F <= gammaMax
      const fnorm2 = g11 * g11 + 2 * g12 * g12 + g22 * g22;
      const inner = g11 * dg11 + 2 * g12 * dg12 + g22 * dg22;
      if (fnorm2 >= maxSq - epsP && inner > 0) {
        const blend = Math.min(1, (fnorm2 - (maxSq - epsP)) / epsP);
        const scale = (blend * inner) / fnorm2;
        dg11 -= scale * g11;
        dg12 -= scale * g12;
        dg22 -= scale * g22;
      }

      const yf1Dot = -betaFilt * yf1 + betaFilt * y1;
      const yf2Dot = -betaFilt * yf2 + betaFilt * y2;
      const uf1Dot = -betaFilt * uf1 + betaFilt * (-u - betaFilt * x);
      return [xDot, th1Dot, th2Dot, yf1Dot, yf2Dot, uf1Dot, dg11, dg12, dg22];
    },
    stopEvent: (_t, state) =>
      Math.max(Math.abs(state[0]), Math.abs(state[1]), Math.abs(state[2])) - LIMIT,
  });
}

export function simulateRlsAdaptive(params = DEFAULT_PARAMS) {
  const composite = runCompositeGradient(params);
  const rls = runRls(params);
  return { composite, rls };
}

function metricsFor(label, result, params, eigRange) {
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
  return { label, peakE, finalE, e1, e2, norm, stopped, endTime: last.time, eigRange };
}

export function formatRlsCsv(params, composite, rls) {
  const header =
    "time_seconds,x_desired,x_composite,x_rls,theta1_hat_composite,theta2_hat_composite,theta1_hat_rls,theta2_hat_rls,theta1_true,theta2_true,lambda_min_gamma,lambda_max_gamma,frob_norm_gamma";
  const dt = 0.05;
  const maxT = params.endTime;
  const lines = [];
  for (let i = 0; ; i++) {
    const t = Math.min(maxT, i * dt);
    const { xd } = referenceAt(t, params.refType);
    const g11 = interpolateAt(rls.samples, t, 6);
    const g12 = interpolateAt(rls.samples, t, 7);
    const g22 = interpolateAt(rls.samples, t, 8);
    const [lMin, lMax] = sym2x2Eigenvalues(g11, g12, g22);
    const fn = frobeniusNorm(g11, g12, g22);
    lines.push(
      [
        t.toFixed(4),
        xd,
        interpolateAt(composite.samples, t, 0),
        interpolateAt(rls.samples, t, 0),
        interpolateAt(composite.samples, t, 1),
        interpolateAt(composite.samples, t, 2),
        interpolateAt(rls.samples, t, 1),
        interpolateAt(rls.samples, t, 2),
        params.theta1,
        params.theta2,
        lMin,
        lMax,
        fn,
      ].join(",")
    );
    if (t >= maxT) break;
  }
  return [header, ...lines, ""].join("\r\n");
}

export function buildViewModel(params = DEFAULT_PARAMS) {
  const { composite, rls } = simulateRlsAdaptive(params);
  const lastRls = rls.samples[rls.samples.length - 1].state;
  const [lMinEnd, lMaxEnd] = sym2x2Eigenvalues(lastRls[6], lastRls[7], lastRls[8]);

  const mComp = metricsFor(
    "Composite gradient",
    composite,
    params,
    `[${params.gamma0.toFixed(1)}, ${params.gamma0.toFixed(1)}]`
  );
  const mRls = metricsFor(
    "RLS composite",
    rls,
    params,
    `[${lMinEnd.toFixed(3)}, ${lMaxEnd.toFixed(2)}]`
  );

  const desiredPoints = [];
  const dt = 0.05;
  for (let i = 0; ; i++) {
    const t = Math.min(params.endTime, i * dt);
    desiredPoints.push({ t, y: referenceAt(t, params.refType).xd });
    if (t >= params.endTime) break;
  }

  const lambdaMinPts = [];
  const lambdaMaxPts = [];
  const frobPts = [];
  for (const s of rls.samples) {
    const [lMin, lMax] = sym2x2Eigenvalues(s.state[6], s.state[7], s.state[8]);
    lambdaMinPts.push({ t: s.time, y: lMin });
    lambdaMaxPts.push({ t: s.time, y: lMax });
    frobPts.push({ t: s.time, y: frobeniusNorm(s.state[6], s.state[7], s.state[8]) });
  }

  const refLabel = params.refType === "const" ? "x_d = 1" : "x_d = sin(t)";
  const status =
    `Reference ${refLabel}, beta = ${params.betaForget.toFixed(2)}, gamma_0 = ${params.gamma0}, ` +
    `gamma_{F,max} = ${params.gammaMax}, normalized: ${params.normalize ? "ON" : "OFF"}. ` +
    `Final ||theta_tilde||: composite gradient = ${mComp.norm.toFixed(4)}, RLS composite = ${mRls.norm.toFixed(4)}. ` +
    `Final Gamma(t) eigenvalues: [${lMinEnd.toFixed(3)}, ${lMaxEnd.toFixed(2)}].`;

  return {
    status,
    tableCaption: "Comparison of composite gradient descent and RLS composite adaptive control. Values rounded to four decimal places.",
    tableRows: [mComp, mRls].map((m) => [
      m.stopped ? `${m.label} (cutoff ${m.endTime.toFixed(1)}s)` : m.label,
      m.peakE.toFixed(4),
      m.finalE.toFixed(4),
      m.e1.toFixed(4),
      m.e2.toFixed(4),
      m.norm.toFixed(4),
      m.eigRange,
    ]),
    csv: formatRlsCsv(params, composite, rls),
    csvFilename: "rls-adaptive-control.csv",
    plots: [
      {
        title: "State tracking",
        yLabel: "x(t)",
        endTime: params.endTime,
        series: [
          {
            name: "Composite gradient",
            color: PALETTE.blue,
            points: composite.samples.map((s) => ({ t: s.time, y: s.state[0] })),
          },
          {
            name: "RLS composite",
            color: PALETTE.orange,
            points: rls.samples.map((s) => ({ t: s.time, y: s.state[0] })),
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
            name: "Composite gradient",
            color: PALETTE.blue,
            points: composite.samples.map((s) => ({ t: s.time, y: s.state[1] })),
          },
          {
            name: "RLS composite",
            color: PALETTE.orange,
            points: rls.samples.map((s) => ({ t: s.time, y: s.state[1] })),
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
            name: "Composite gradient",
            color: PALETTE.blue,
            points: composite.samples.map((s) => ({ t: s.time, y: s.state[2] })),
          },
          {
            name: "RLS composite",
            color: PALETTE.orange,
            points: rls.samples.map((s) => ({ t: s.time, y: s.state[2] })),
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
      {
        title: "RLS gain matrix Gamma(t)",
        yLabel: "Gain norm / eig",
        endTime: params.endTime,
        series: [
          {
            name: "lambda_max(Gamma)",
            color: PALETTE.blue,
            points: lambdaMaxPts,
          },
          {
            name: "||Gamma||_F",
            color: PALETTE.orange,
            dash: "7 4",
            points: frobPts,
          },
          {
            name: "lambda_min(Gamma)",
            color: PALETTE.green,
            points: lambdaMinPts,
          },
          {
            name: `Bound gamma_{F,max} = ${params.gammaMax}`,
            color: PALETTE.slate,
            dash: "4 4",
            strokeWidth: 1.6,
            points: [
              { t: 0, y: params.gammaMax },
              { t: params.endTime, y: params.gammaMax },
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
    rootId: "rls-adaptive-demo",
    initialState: {
      betaFilt: DEFAULT_PARAMS.betaFilt,
      k: DEFAULT_PARAMS.k,
      theta1: DEFAULT_PARAMS.theta1,
      theta2: DEFAULT_PARAMS.theta2,
      x0: DEFAULT_PARAMS.x0,
      thetaHat1_0: DEFAULT_PARAMS.thetaHat1_0,
      thetaHat2_0: DEFAULT_PARAMS.thetaHat2_0,
      endTime: DEFAULT_PARAMS.endTime,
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
      { key: "betaForget", label: "Forgetting factor beta", type: "range", min: 0, max: 1, step: 0.05, default: DEFAULT_PARAMS.betaForget },
      { key: "gamma0", label: "Initial gain gamma_0", type: "range", min: 1, max: 25, step: 1, default: DEFAULT_PARAMS.gamma0 },
      { key: "gammaMax", label: "Projection bound gamma_{F,max}", type: "range", min: 40, max: 150, step: 5, default: DEFAULT_PARAMS.gammaMax },
      {
        key: "normalize",
        label: "Normalize regressor (1 + ||Y_f||^2)",
        type: "checkbox",
        default: DEFAULT_PARAMS.normalize,
      },
    ],
    presets: [
      {
        label: "RLS with forgetting & projection (beta = 0.3)",
        values: { ...DEFAULT_PARAMS },
      },
      {
        label: "Pure RLS, no forgetting (beta = 0)",
        values: { ...DEFAULT_PARAMS, betaForget: 0 },
      },
      {
        label: "Constant reference (x_d = 1, beta = 0.3)",
        values: { ...DEFAULT_PARAMS, refType: "const", betaForget: 0.3 },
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
    tableColumns: [
      "Controller",
      "Peak |e|",
      "Final |e|",
      "Final |theta_tilde_1|",
      "Final |theta_tilde_2|",
      "Final ||theta_tilde||",
      "Final Gamma eigs",
    ],
    csvNote: "The CSV samples both controllers and the RLS gain matrix metrics on a uniform 0.05-second grid.",
    run: buildViewModel,
  });
}
