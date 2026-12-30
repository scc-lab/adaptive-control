import { integrateTrajectory } from "../shared/simulation.js";
import { Dopri } from "../shared/vendor/dopri-1.0.1.js";
import { PALETTE } from "../shared/svg.js";
import { mountSimulation } from "../shared/ui.js";

export const DEFAULT_PARAMS = {
  refType: "const",
  paramJump: false,
  minEigExp: -3,
  eigImprove: 1.05,
  km: 10,
  kc: 1,
  gamma: 50,
  stackSize: 50,
  logScale: true,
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
  const {
    refType,
    paramJump,
    minEigExp = DEFAULT_PARAMS.minEigExp,
    eigImprove = DEFAULT_PARAMS.eigImprove,
    beta,
    k,
    gamma,
    kc,
    km,
    stackSize,
    x0,
    thetaHat1_0,
    thetaHat2_0,
    endTime,
  } = params;

  const yTarget = Math.pow(10, minEigExp);
  const delta = eigImprove;
  const N = Math.max(2, Math.round(stackSize));
  // Ordered oldest (index 0) to newest (index filled - 1)
  const yf1Data = new Float64Array(N);
  const yf2Data = new Float64Array(N);
  const ufData = new Float64Array(N);
  let filled = 0;

  let scrY00 = 0;
  let scrY01 = 0;
  let scrY11 = 0;
  let scrU0 = 0;
  let scrU1 = 0;
  let stackUpdates = 0;
  let postJumpUpdates = 0;

  const tSwitch = endTime / 2;
  const stepBoundaries = [];
  for (let i = 1; ; i++) {
    const t = Math.min(endTime, i * DT_STACK);
    if (
      paramJump &&
      stepBoundaries.length > 0 &&
      stepBoundaries[stepBoundaries.length - 1] < tSwitch &&
      t > tSwitch
    ) {
      stepBoundaries.push(tSwitch);
    }
    stepBoundaries.push(t);
    if (t >= endTime) break;
  }

  let state = [x0, thetaHat1_0, thetaHat2_0, 0, 0, 0];
  let tCur = 0;
  let stopped = false;
  const samples = [{ time: 0, state: [...state] }];
  const eigHistory = [{ t: 0, y: 0 }];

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
      eigHistory.push({ t: tCur, y: Math.max(0, sym2x2Eigenvalues(scrY00, scrY01, scrY11)[0]) });
      stopped = true;
      break;
    }

    // Algorithm 1: Concurrent Learning Data Selection
    const x = state[0];
    const yf1 = state[3];
    const yf2 = state[4];
    const uf1 = state[5];
    const uf = uf1 + beta * x - beta * Math.exp(-beta * tCur) * x0;
    const yf1Sq = yf1 * yf1;
    const yf12 = yf1 * yf2;
    const yf2Sq = yf2 * yf2;

    if (filled < N) {
      yf1Data[filled] = yf1;
      yf2Data[filled] = yf2;
      ufData[filled] = uf;
      filled += 1;
      scrY00 += yf1Sq;
      scrY01 += yf12;
      scrY11 += yf2Sq;
      scrU0 += yf1 * uf;
      scrU1 += yf2 * uf;
      stackUpdates += 1;
      if (paramJump && tCur > tSwitch) postJumpUpdates += 1;
    } else {
      const [curMinEig] = sym2x2Eigenvalues(scrY00, scrY01, scrY11);
      let chosen = -1;
      if (curMinEig >= yTarget) {
        for (let j = 0; j < N; j++) {
          const oy1 = yf1Data[j];
          const oy2 = yf2Data[j];
          const [l1] = sym2x2Eigenvalues(
            scrY00 - oy1 * oy1 + yf1Sq,
            scrY01 - oy1 * oy2 + yf12,
            scrY11 - oy2 * oy2 + yf2Sq
          );
          if (l1 >= yTarget) {
            chosen = j;
            break;
          }
        }
      } else {
        for (let j = 0; j < N; j++) {
          const oy1 = yf1Data[j];
          const oy2 = yf2Data[j];
          const [l1, l2] = sym2x2Eigenvalues(
            scrY00 - oy1 * oy1 + yf1Sq,
            scrY01 - oy1 * oy2 + yf12,
            scrY11 - oy2 * oy2 + yf2Sq
          );
          let newMinNz = -Infinity;
          if (l1 > ZERO_EIG_SQ) newMinNz = l1;
          if (l2 > ZERO_EIG_SQ) newMinNz = newMinNz === -Infinity ? l2 : Math.min(newMinNz, l2);
          if (
            l1 >= yTarget ||
            (curMinEig > ZERO_EIG_SQ && l1 >= delta * curMinEig) ||
            (curMinEig <= ZERO_EIG_SQ && newMinNz > curMinEig)
          ) {
            chosen = j;
            break;
          }
        }
      }

      if (chosen >= 0) {
        for (let m = chosen; m < N - 1; m++) {
          yf1Data[m] = yf1Data[m + 1];
          yf2Data[m] = yf2Data[m + 1];
          ufData[m] = ufData[m + 1];
        }
        yf1Data[N - 1] = yf1;
        yf2Data[N - 1] = yf2;
        ufData[N - 1] = uf;

        // Recompute exact sums from stored stack entries
        let y00 = 0;
        let y01 = 0;
        let y11 = 0;
        let u0 = 0;
        let u1 = 0;
        for (let m = 0; m < N; m++) {
          const a = yf1Data[m];
          const b = yf2Data[m];
          const c = ufData[m];
          y00 += a * a;
          y01 += a * b;
          y11 += b * b;
          u0 += a * c;
          u1 += b * c;
        }
        scrY00 = y00;
        scrY01 = y01;
        scrY11 = y11;
        scrU0 = u0;
        scrU1 = u1;
        stackUpdates += 1;
        if (paramJump && tCur > tSwitch) postJumpUpdates += 1;
      }
    }

    const [curEigAfter] = sym2x2Eigenvalues(scrY00, scrY01, scrY11);
    samples.push({ time: tCur, state: [...state] });
    eigHistory.push({ t: tCur, y: Math.max(0, curEigAfter) });
  }

  const finalMinEig = eigHistory[eigHistory.length - 1].y;
  return { samples, eigHistory, stopped, stackUpdates, postJumpUpdates, finalMinEig, yTarget };
}

export function simulateMemoryAdaptive(params = DEFAULT_PARAMS) {
  const traditional = runStandard(params, "traditional");
  const composite = runStandard(params, "composite");
  const memory = runMemory(params);
  return { traditional, composite, memory };
}

function trackingErrorPoints(result, params) {
  return result.samples.map((s) => ({
    t: s.time,
    y: Math.abs(referenceAt(s.time, params.refType).xd - s.state[0]),
  }));
}

function paramErrorPoints(result, params) {
  return result.samples.map((s) => {
    const [t1, t2] = thetaAt(s.time, params);
    return {
      t: s.time,
      y: Math.hypot(t1 - s.state[1], t2 - s.state[2]),
    };
  });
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
  let extra = "—";
  if (typeof result.stackUpdates === "number") {
    const updText = params.paramJump
      ? `${result.stackUpdates} (${result.postJumpUpdates} post-jump)`
      : `${result.stackUpdates} updates`;
    extra = `${updText}; lambda_min = ${result.finalMinEig.toExponential(2)}`;
  }
  return { label, peakE, finalE, e1, e2, norm, stopped, endTime: last.time, extra };
}

export function formatMemoryCsv(params, traditional, composite, memory) {
  const header =
    "time_seconds,x_desired,theta1_true,theta2_true,e_abs_traditional,e_abs_composite,e_abs_memory,theta_tilde_norm_traditional,theta_tilde_norm_composite,theta_tilde_norm_memory,lambda_min_Y,x_traditional,x_composite,x_memory,theta1_hat_traditional,theta2_hat_traditional,theta1_hat_composite,theta2_hat_composite,theta1_hat_memory,theta2_hat_memory";
  const eigSamples = memory.eigHistory.map((p) => ({ time: p.t, state: [p.y] }));
  const dt = 0.05;
  const maxT = params.endTime;
  const lines = [];
  for (let i = 0; ; i++) {
    const t = Math.min(maxT, i * dt);
    const { xd } = referenceAt(t, params.refType);
    const [t1, t2] = thetaAt(t, params);
    const xt = interpolateAt(traditional.samples, t, 0);
    const xc = interpolateAt(composite.samples, t, 0);
    const xm = interpolateAt(memory.samples, t, 0);
    const t1t = interpolateAt(traditional.samples, t, 1);
    const t2t = interpolateAt(traditional.samples, t, 2);
    const t1c = interpolateAt(composite.samples, t, 1);
    const t2c = interpolateAt(composite.samples, t, 2);
    const t1m = interpolateAt(memory.samples, t, 1);
    const t2m = interpolateAt(memory.samples, t, 2);
    lines.push(
      [
        t.toFixed(4),
        xd,
        t1,
        t2,
        Math.abs(xd - xt),
        Math.abs(xd - xc),
        Math.abs(xd - xm),
        Math.hypot(t1 - t1t, t2 - t2t),
        Math.hypot(t1 - t1c, t2 - t2c),
        Math.hypot(t1 - t1m, t2 - t2m),
        interpolateAt(eigSamples, t, 0),
        xt,
        xc,
        xm,
        t1t,
        t2t,
        t1c,
        t2c,
        t1m,
        t2m,
      ].join(",")
    );
    if (t >= maxT) break;
  }
  return [header, ...lines, ""].join("\r\n");
}

export function buildViewModel(params = DEFAULT_PARAMS) {
  const { traditional, composite, memory } = simulateMemoryAdaptive(params);
  const mTrad = metricsFor("Traditional", traditional, params);
  const mComp = metricsFor("Composite", composite, params);
  const mMem = metricsFor("Memory (CL)", memory, params);
  const yScale = params.logScale === false ? "linear" : "log";
  const yTarget = Math.pow(10, params.minEigExp ?? DEFAULT_PARAMS.minEigExp);
  const delta = params.eigImprove ?? DEFAULT_PARAMS.eigImprove;

  const markers = params.paramJump
    ? [{ time: params.endTime / 2, label: "theta jump", color: "#6c757d" }]
    : [];
  const refLabel = params.refType === "const" ? "x_d = 1" : "x_d = sin(t)";

  const jumpText = params.paramJump
    ? `post-jump updates: ${memory.postJumpUpdates}, `
    : "";
  const status =
    `Reference ${refLabel}, jump ${params.paramJump ? "ON (7.5 s)" : "OFF"}, ` +
    `y_bar = ${yTarget.toExponential(1)}, delta = ${delta.toFixed(2)}. ` +
    `Final ||theta_tilde||: traditional = ${mTrad.norm.toExponential(2)}, ` +
    `composite = ${mComp.norm.toExponential(2)}, memory = ${mMem.norm.toExponential(2)} ` +
    `(${jumpText}total stack updates: ${memory.stackUpdates}, final lambda_min = ${memory.finalMinEig.toExponential(2)}).`;

  return {
    status,
    tableCaption:
      "Comparison of traditional, composite, and memory-based (Algorithm 1 concurrent learning) controllers.",
    tableRows: [mTrad, mComp, mMem].map((m) => [
      m.stopped ? `${m.label} (cutoff ${m.endTime.toFixed(1)}s)` : m.label,
      m.peakE.toFixed(4),
      m.finalE.toExponential(2),
      m.e1.toExponential(2),
      m.e2.toExponential(2),
      m.norm.toExponential(2),
      m.extra,
    ]),
    csv: formatMemoryCsv(params, traditional, composite, memory),
    csvFilename: "memory-adaptive-control.csv",
    plots: [
      {
        title: "Tracking error |e(t)| = |x_d(t) - x(t)|",
        yLabel: "|e(t)|",
        yScale,
        logFloor: 1e-6,
        endTime: params.endTime,
        verticalMarkers: markers,
        series: [
          {
            name: "Traditional",
            color: PALETTE.blue,
            points: trackingErrorPoints(traditional, params),
          },
          {
            name: "Composite",
            color: PALETTE.orange,
            points: trackingErrorPoints(composite, params),
          },
          {
            name: "Memory (CL)",
            color: PALETTE.green,
            points: trackingErrorPoints(memory, params),
          },
        ],
      },
      {
        title: "Parameter estimation error ||theta_tilde(t)||",
        yLabel: "||theta_tilde(t)||",
        yScale,
        logFloor: 1e-5,
        endTime: params.endTime,
        verticalMarkers: markers,
        series: [
          {
            name: "Traditional",
            color: PALETTE.blue,
            points: paramErrorPoints(traditional, params),
          },
          {
            name: "Composite",
            color: PALETTE.orange,
            points: paramErrorPoints(composite, params),
          },
          {
            name: "Memory (CL)",
            color: PALETTE.green,
            points: paramErrorPoints(memory, params),
          },
        ],
      },
      {
        title: "History stack conditioning lambda_min(Y(t))",
        yLabel: "lambda_min(Y)",
        yScale,
        logFloor: 1e-6,
        endTime: params.endTime,
        verticalMarkers: markers,
        series: [
          {
            name: "lambda_min(Y)",
            color: PALETTE.green,
            points: memory.eigHistory,
          },
          {
            name: `Target y_bar = ${yTarget.toExponential(1)}`,
            color: PALETTE.slate,
            dash: "6 4",
            strokeWidth: 1.8,
            points: [
              { t: 0, y: yTarget },
              { t: params.endTime, y: yTarget },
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
      {
        key: "minEigExp",
        label: "Target eigenvalue log10(y_bar)",
        type: "range",
        min: -5,
        max: 0.5,
        step: 0.25,
        default: DEFAULT_PARAMS.minEigExp,
        help: "Target threshold y_bar = 10^(value). Raising above ~10^-1 prevents post-jump refresh.",
      },
      {
        key: "eigImprove",
        label: "Improvement factor delta",
        type: "range",
        min: 1.0,
        max: 2.0,
        step: 0.05,
        default: DEFAULT_PARAMS.eigImprove,
        help: "Algorithm 1 minimum eigenvalue multiplier when below y_bar.",
      },
      {
        key: "stackSize",
        label: "History stack size N",
        type: "range",
        min: 10,
        max: 100,
        step: 5,
        default: DEFAULT_PARAMS.stackSize,
      },
      {
        key: "km",
        label: "Memory gain k_m",
        type: "range",
        min: 0,
        max: 30,
        step: 0.5,
        default: DEFAULT_PARAMS.km,
      },
      {
        key: "kc",
        label: "Composite gain k_c",
        type: "range",
        min: 0,
        max: 10,
        step: 0.5,
        default: DEFAULT_PARAMS.kc,
      },
      {
        key: "gamma",
        label: "Adaptation gain gamma",
        type: "range",
        min: 5,
        max: 100,
        step: 5,
        default: DEFAULT_PARAMS.gamma,
      },
      {
        key: "logScale",
        label: "Log scale y-axis",
        type: "checkbox",
        default: DEFAULT_PARAMS.logScale,
      },
    ],
    presets: [
      {
        label: "Interval excitation (x_d = 1, fixed theta)",
        values: { ...DEFAULT_PARAMS, refType: "const", paramJump: false, minEigExp: -3, eigImprove: 1.05 },
      },
      {
        label: "Alert CL (x_d = sin t, jump, y_bar = 1e-2)",
        values: { ...DEFAULT_PARAMS, refType: "sin", paramJump: true, minEigExp: -2, eigImprove: 1.05 },
      },
      {
        label: "Stale CL: high threshold (y_bar = 10^-0.5)",
        values: { ...DEFAULT_PARAMS, refType: "sin", paramJump: true, minEigExp: -0.5, eigImprove: 1.05 },
      },
      {
        label: "Stale CL: no excitation (x_d = 1, jump)",
        values: { ...DEFAULT_PARAMS, refType: "const", paramJump: true, minEigExp: -3, eigImprove: 1.05 },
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
      "History stack",
    ],
    csvNote: "The CSV samples errors, states, estimates, and lambda_min(Y) on a uniform 0.05-second grid.",
    run: buildViewModel,
  });
}
