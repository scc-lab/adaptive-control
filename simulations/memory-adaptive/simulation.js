import { integrateTrajectory } from "../shared/simulation.js";
import { Dopri } from "../shared/vendor/dopri-1.0.1.js";
import { PALETTE } from "../shared/svg.js";
import { mountSimulation } from "../shared/ui.js";

export const DEFAULT_PARAMS = {
  refType: "const",
  paramJump: false,
  km: 10,
  kc: 1,
  gamma: 50,
  stackSize: 50,
  beta: 1,
  k: 5,
  theta1: 2,
  theta2: -1.5,
  x0: 2.5,
  thetaHat1_0: -3,
  thetaHat2_0: 4,
  endTime: 15,
};

const LIMIT = 500;
const DT_STACK = 0.02;
const MIN_EIG_THRESHOLD = 1e-5;
const ZERO_EIG_SQ = 1e-20;

export function sym2x2Eigenvalues(a, b, d) {
  const halfTrace = 0.5 * (a + d);
  const diff = 0.5 * (a - d);
  const disc = Math.sqrt(diff * diff + b * b);
  return [halfTrace - disc, halfTrace + disc];
}

export function referenceAt(t, refType) {
  if (refType === "const") return { xd: 1, xdDot: 0 };
  return { xd: Math.sin(t), xdDot: Math.cos(t) };
}

export function thetaAt(t, params) {
  if (params.paramJump && t > params.endTime / 2) {
    return [2 * params.theta1, 0.5 * params.theta2];
  }
  return [params.theta1, params.theta2];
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

function runStandard(params, mode) {
  const { refType, paramJump, beta, k, gamma, kc, x0, thetaHat1_0, thetaHat2_0, endTime } = params;
  const breakpoints = paramJump ? [endTime / 2] : [];
  return integrateTrajectory({
    initialState: [x0, thetaHat1_0, thetaHat2_0, 0, 0, 0],
    endTime,
    breakpoints,
    relativeTolerance: 1e-6,
    absoluteTolerance: 1e-8,
    maxStep: 0.05,
    derivative: (t, state, segment) => {
      const [x, th1, th2, yf1, yf2, uf1] = state;
      const { xd, xdDot } = referenceAt(t, refType);
      const t1 = paramJump && segment === 1 ? 2 * params.theta1 : params.theta1;
      const t2 = paramJump && segment === 1 ? 0.5 * params.theta2 : params.theta2;
      const e = xd - x;
      const y1 = x * Math.abs(x);
      const y2 = x;
      const uf = uf1 + beta * x - beta * Math.exp(-beta * t) * x0;
      const eps = uf - (yf1 * th1 + yf2 * th2);
      const u = -(y1 * th1 + y2 * th2) + k * e + xdDot;

      const xDot = t1 * y1 + t2 * y2 + u;
      const yf1Dot = -beta * yf1 + beta * y1;
      const yf2Dot = -beta * yf2 + beta * y2;
      const uf1Dot = -beta * uf1 + beta * (-u - beta * x);

      let th1Dot = -gamma * y1 * e;
      let th2Dot = -gamma * y2 * e;
      if (mode === "composite") {
        th1Dot += kc * gamma * yf1 * eps;
        th2Dot += kc * gamma * yf2 * eps;
      }
      return [xDot, th1Dot, th2Dot, yf1Dot, yf2Dot, uf1Dot];
    },
    stopEvent: (_t, state) =>
      Math.max(Math.abs(state[0]), Math.abs(state[1]), Math.abs(state[2])) - LIMIT,
  });
}

function runMemory(params) {
  const { refType, paramJump, beta, k, gamma, kc, km, stackSize, x0, thetaHat1_0, thetaHat2_0, endTime } = params;
  const N = Math.max(2, Math.round(stackSize));
  const yf1Data = new Float64Array(N);
  const yf2Data = new Float64Array(N);
  const ufData = new Float64Array(N);
  // Ring buffer: oldest entry sits at cursor, overwritten in place
  let cursor = 0;

  let scrY00 = 0;
  let scrY01 = 0;
  let scrY11 = 0;
  let scrU0 = 0;
  let scrU1 = 0;
  let stackUpdates = 0;

  const tSwitch = endTime / 2;
  const stepBoundaries = [];
  for (let i = 1; ; i++) {
    const t = Math.min(endTime, i * DT_STACK);
    if (paramJump && stepBoundaries.length > 0 && stepBoundaries[stepBoundaries.length - 1] < tSwitch && t > tSwitch) {
      stepBoundaries.push(tSwitch);
    }
    stepBoundaries.push(t);
    if (t >= endTime) break;
  }

  let state = [x0, thetaHat1_0, thetaHat2_0, 0, 0, 0];
  let tCur = 0;
  let stopped = false;
  const samples = [{ time: 0, state: [...state] }];

  let activeT1 = params.theta1;
  let activeT2 = params.theta2;

  const rhs = (t, s, out) => {
    const x = s[0];
    const th1 = s[1];
    const th2 = s[2];
    const yf1 = s[3];
    const yf2 = s[4];
    const uf1 = s[5];
    const { xd, xdDot } = referenceAt(t, refType);
    const e = xd - x;
    const y1 = x * Math.abs(x);
    const y2 = x;
    const uf = uf1 + beta * x - beta * Math.exp(-beta * t) * x0;
    const eps = uf - (yf1 * th1 + yf2 * th2);
    const u = -(y1 * th1 + y2 * th2) + k * e + xdDot;

    out[0] = activeT1 * y1 + activeT2 * y2 + u;
    const mem0 = scrU0 - (scrY00 * th1 + scrY01 * th2);
    const mem1 = scrU1 - (scrY01 * th1 + scrY11 * th2);
    out[1] = -gamma * y1 * e + kc * gamma * yf1 * eps + km * gamma * mem0;
    out[2] = -gamma * y2 * e + kc * gamma * yf2 * eps + km * gamma * mem1;
    out[3] = -beta * yf1 + beta * y1;
    out[4] = -beta * yf2 + beta * y2;
    out[5] = -beta * uf1 + beta * (-u - beta * x);
  };

  for (let idx = 0; idx < stepBoundaries.length; idx++) {
    const tNext = stepBoundaries[idx];
    if (tNext <= tCur) continue;
    if (paramJump && tCur >= tSwitch - 1e-12) {
      activeT1 = 2 * params.theta1;
      activeT2 = 0.5 * params.theta2;
    } else {
      activeT1 = params.theta1;
      activeT2 = params.theta2;
    }

    const solver = new Dopri(rhs, 6, {
      atol: 1e-8,
      rtol: 1e-6,
      stepSizeMax: DT_STACK,
      tcrit: [tNext],
    });
    solver.initialise(tCur, state);
    const sol = solver.run(tNext);
    state = [...sol([tNext])[0]];
    tCur = tNext;

    if (state.some((v) => !Number.isFinite(v))) {
      throw new Error("Memory controller produced a non-finite state.");
    }
    if (Math.max(Math.abs(state[0]), Math.abs(state[1]), Math.abs(state[2])) >= LIMIT) {
      samples.push({ time: tCur, state: [...state] });
      stopped = true;
      break;
    }

    // Check history stack update (mirrors scalarMemoryAdaptiveControl.m eventsFun)
    const x = state[0];
    const yf1 = state[3];
    const yf2 = state[4];
    const uf1 = state[5];
    const uf = uf1 + beta * x - beta * Math.exp(-beta * tCur) * x0;

    const oldY1 = yf1Data[cursor];
    const oldY2 = yf2Data[cursor];
    const oldUf = ufData[cursor];

    const newY00 = scrY00 - oldY1 * oldY1 + yf1 * yf1;
    const newY01 = scrY01 - oldY1 * oldY2 + yf1 * yf2;
    const newY11 = scrY11 - oldY2 * oldY2 + yf2 * yf2;

    const [curMinEig] = sym2x2Eigenvalues(scrY00, scrY01, scrY11);
    const [lam1, lam2] = sym2x2Eigenvalues(newY00, newY01, newY11);
    const newMinEig = Math.min(lam1, lam2);
    let newMinEigNz = -Infinity;
    if (lam1 > ZERO_EIG_SQ) newMinEigNz = Math.min(newMinEigNz === -Infinity ? lam1 : newMinEigNz, lam1);
    if (lam2 > ZERO_EIG_SQ) newMinEigNz = Math.min(newMinEigNz === -Infinity ? lam2 : newMinEigNz, lam2);

    const improves = newMinEigNz > curMinEig && curMinEig < MIN_EIG_THRESHOLD;
    const meetsTarget = newMinEig >= MIN_EIG_THRESHOLD;

    if (improves || meetsTarget) {
      yf1Data[cursor] = yf1;
      yf2Data[cursor] = yf2;
      ufData[cursor] = uf;
      cursor = (cursor + 1) % N;
      scrY00 = newY00;
      scrY01 = newY01;
      scrY11 = newY11;
      scrU0 = scrU0 - oldY1 * oldUf + yf1 * uf;
      scrU1 = scrU1 - oldY2 * oldUf + yf2 * uf;
      stackUpdates += 1;
    }

    samples.push({ time: tCur, state: [...state] });
  }

  // Recompute final min eigenvalue accurately from stored entries
  let exactY00 = 0;
  let exactY01 = 0;
  let exactY11 = 0;
  for (let i = 0; i < N; i++) {
    exactY00 += yf1Data[i] * yf1Data[i];
    exactY01 += yf1Data[i] * yf2Data[i];
    exactY11 += yf2Data[i] * yf2Data[i];
  }
  const [finalMinEig] = sym2x2Eigenvalues(exactY00, exactY01, exactY11);

  return { samples, stopped, stackUpdates, finalMinEig };
}

export function simulateMemoryAdaptive(params = DEFAULT_PARAMS) {
  const traditional = runStandard(params, "traditional");
  const composite = runStandard(params, "composite");
  const memory = runMemory(params);
  return { traditional, composite, memory };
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
  const [trueT1, trueT2] = thetaAt(last.time, params);
  const finalE = Math.abs(xd - last.state[0]);
  const e1 = Math.abs(trueT1 - last.state[1]);
  const e2 = Math.abs(trueT2 - last.state[2]);
  const norm = Math.hypot(e1, e2);
  return {
    label,
    peakE,
    finalE,
    e1,
    e2,
    norm,
    stopped,
    endTime: last.time,
    extra:
      typeof result.stackUpdates === "number"
        ? `${result.stackUpdates} updates; lambda_min = ${result.finalMinEig.toExponential(2)}`
        : "—",
  };
}

export function formatMemoryCsv(params, traditional, composite, memory) {
  const header =
    "time_seconds,x_desired,theta1_true,theta2_true,x_traditional,x_composite,x_memory,theta1_hat_traditional,theta2_hat_traditional,theta1_hat_composite,theta2_hat_composite,theta1_hat_memory,theta2_hat_memory";
  const dt = 0.05;
  const maxT = params.endTime;
  const lines = [];
  for (let i = 0; ; i++) {
    const t = Math.min(maxT, i * dt);
    const { xd } = referenceAt(t, params.refType);
    const [t1, t2] = thetaAt(t, params);
    lines.push(
      [
        t.toFixed(4),
        xd,
        t1,
        t2,
        interpolateAt(traditional.samples, t, 0),
        interpolateAt(composite.samples, t, 0),
        interpolateAt(memory.samples, t, 0),
        interpolateAt(traditional.samples, t, 1),
        interpolateAt(traditional.samples, t, 2),
        interpolateAt(composite.samples, t, 1),
        interpolateAt(composite.samples, t, 2),
        interpolateAt(memory.samples, t, 1),
        interpolateAt(memory.samples, t, 2),
      ].join(",")
    );
    if (t >= maxT) break;
  }
  return [header, ...lines, ""].join("\r\n");
}

function buildTrueThetaSeries(params, index) {
  const tEnd = params.endTime;
  const base = index === 0 ? params.theta1 : params.theta2;
  if (!params.paramJump) {
    return [
      { t: 0, y: base },
      { t: tEnd, y: base },
    ];
  }
  const tSw = tEnd / 2;
  const jumped = index === 0 ? 2 * params.theta1 : 0.5 * params.theta2;
  return [
    { t: 0, y: base },
    { t: tSw, y: base },
    { t: tSw, y: jumped },
    { t: tEnd, y: jumped },
  ];
}

export function buildViewModel(params = DEFAULT_PARAMS) {
  const { traditional, composite, memory } = simulateMemoryAdaptive(params);
  const mTrad = metricsFor("Traditional", traditional, params);
  const mComp = metricsFor("Composite", composite, params);
  const mMem = metricsFor("Memory (CL)", memory, params);

  const desiredPoints = [];
  const dt = 0.05;
  for (let i = 0; ; i++) {
    const t = Math.min(params.endTime, i * dt);
    desiredPoints.push({ t, y: referenceAt(t, params.refType).xd });
    if (t >= params.endTime) break;
  }

  const markers = params.paramJump
    ? [{ time: params.endTime / 2, label: "theta jump", color: "#6c757d" }]
    : [];
  const refLabel = params.refType === "const" ? "x_d = 1" : "x_d = sin(t)";

  const status =
    `Reference ${refLabel}, parameter jump ${params.paramJump ? "ON (t = 7.5 s)" : "OFF"}, ` +
    `theta(0) = [${params.theta1.toFixed(1)}, ${params.theta2.toFixed(1)}]. ` +
    `Final ||theta_tilde||: traditional = ${mTrad.norm.toFixed(4)}, ` +
    `composite = ${mComp.norm.toFixed(4)}, memory = ${mMem.norm.toFixed(4)} ` +
    `(stack updates: ${memory.stackUpdates}, lambda_min = ${memory.finalMinEig.toExponential(2)}).`;

  return {
    status,
    tableCaption: "Comparison of traditional, composite, and memory-based (concurrent learning) controllers. Values rounded to four decimal places.",
    tableRows: [mTrad, mComp, mMem].map((m) => [
      m.stopped ? `${m.label} (cutoff ${m.endTime.toFixed(1)}s)` : m.label,
      m.peakE.toFixed(4),
      m.finalE.toFixed(4),
      m.e1.toFixed(4),
      m.e2.toFixed(4),
      m.norm.toFixed(4),
      m.extra,
    ]),
    csv: formatMemoryCsv(params, traditional, composite, memory),
    csvFilename: "memory-adaptive-control.csv",
    plots: [
      {
        title: "State tracking",
        yLabel: "x(t)",
        endTime: params.endTime,
        verticalMarkers: markers,
        series: [
          {
            name: "Traditional",
            color: PALETTE.blue,
            points: traditional.samples.map((s) => ({ t: s.time, y: s.state[0] })),
          },
          {
            name: "Composite",
            color: PALETTE.orange,
            points: composite.samples.map((s) => ({ t: s.time, y: s.state[0] })),
          },
          {
            name: "Memory (CL)",
            color: PALETTE.green,
            points: memory.samples.map((s) => ({ t: s.time, y: s.state[0] })),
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
        verticalMarkers: markers,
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
            name: "Memory (CL)",
            color: PALETTE.green,
            points: memory.samples.map((s) => ({ t: s.time, y: s.state[1] })),
          },
          {
            name: "True theta_1(t)",
            color: PALETTE.slate,
            dash: "6 4",
            strokeWidth: 1.8,
            points: buildTrueThetaSeries(params, 0),
          },
        ],
      },
      {
        title: "Parameter estimate theta_hat_2",
        yLabel: "theta_hat_2",
        endTime: params.endTime,
        verticalMarkers: markers,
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
            name: "Memory (CL)",
            color: PALETTE.green,
            points: memory.samples.map((s) => ({ t: s.time, y: s.state[2] })),
          },
          {
            name: "True theta_2(t)",
            color: PALETTE.slate,
            dash: "6 4",
            strokeWidth: 1.8,
            points: buildTrueThetaSeries(params, 1),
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
    rootId: "memory-adaptive-demo",
    initialState: {
      theta1: DEFAULT_PARAMS.theta1,
      theta2: DEFAULT_PARAMS.theta2,
      x0: DEFAULT_PARAMS.x0,
      thetaHat1_0: DEFAULT_PARAMS.thetaHat1_0,
      thetaHat2_0: DEFAULT_PARAMS.thetaHat2_0,
      beta: DEFAULT_PARAMS.beta,
      k: DEFAULT_PARAMS.k,
      endTime: DEFAULT_PARAMS.endTime,
    },
    controls: [
      {
        key: "refType",
        label: "Reference trajectory",
        type: "select",
        default: DEFAULT_PARAMS.refType,
        options: [
          { value: "const", label: "Constant: x_d(t) = 1" },
          { value: "sin", label: "Sinusoid: x_d(t) = sin(t)" },
        ],
      },
      {
        key: "paramJump",
        label: "Jump true parameters at t = 7.5 s",
        type: "checkbox",
        default: DEFAULT_PARAMS.paramJump,
        help: "Switches theta to [2 theta_1, 0.5 theta_2] halfway through.",
      },
      { key: "km", label: "Memory gain k_m", type: "range", min: 0, max: 30, step: 0.5, default: DEFAULT_PARAMS.km },
      { key: "kc", label: "Composite gain k_c", type: "range", min: 0, max: 10, step: 0.5, default: DEFAULT_PARAMS.kc },
      { key: "gamma", label: "Adaptation gain gamma", type: "range", min: 5, max: 100, step: 5, default: DEFAULT_PARAMS.gamma },
      { key: "stackSize", label: "History stack size N", type: "range", min: 10, max: 100, step: 5, default: DEFAULT_PARAMS.stackSize },
    ],
    presets: [
      {
        label: "Interval excitation (x_d = 1, fixed theta)",
        values: { ...DEFAULT_PARAMS, refType: "const", paramJump: false },
      },
      {
        label: "Alertness with PE (x_d = sin t, midpoint jump)",
        values: { ...DEFAULT_PARAMS, refType: "sin", paramJump: true },
      },
      {
        label: "Stale memory (x_d = 1, midpoint jump)",
        values: { ...DEFAULT_PARAMS, refType: "const", paramJump: true },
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
    tableColumns: ["Controller", "Peak |e|", "Final |e|", "Final |theta_tilde_1|", "Final |theta_tilde_2|", "Final ||theta_tilde||", "History stack"],
    csvNote: "The CSV samples all three controllers on a uniform 0.05-second grid.",
    run: buildViewModel,
  });
}
