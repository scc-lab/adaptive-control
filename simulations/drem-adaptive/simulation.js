import { Dopri } from "../shared/vendor/dopri-1.0.1.js";
import { PALETTE } from "../shared/svg.js";
import { mountSimulation } from "../shared/ui.js";

export const DEFAULT_PARAMS = {
  refType: "const",
  gamma1: 50,
  gamma2: 50,
  kDrem: 200,
  km: 10,
  kc: 1,
  logScale: true,
  beta: 1,
  k: 5,
  stackSize: 50,
  minEig: 1e-3,
  eigImprove: 1.05,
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

function runStackController(params, mode) {
  const {
    refType,
    gamma1,
    gamma2,
    kDrem,
    km,
    kc,
    beta,
    k,
    stackSize,
    minEig,
    eigImprove,
    theta1,
    theta2,
    x0,
    thetaHat1_0,
    thetaHat2_0,
    endTime,
  } = params;

  const N = Math.max(2, Math.round(stackSize));
  const yf1Data = new Float64Array(N);
  const yf2Data = new Float64Array(N);
  const ufData = new Float64Array(N);
  let filled = 0;

  let scrY00 = 0;
  let scrY01 = 0;
  let scrY11 = 0;
  let scrU0 = 0;
  let scrU1 = 0;

  let state = [x0, thetaHat1_0, thetaHat2_0, 0, 0, 0];
  let tCur = 0;
  let stopped = false;
  const samples = [{ time: 0, state: [...state] }];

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

    out[0] = theta1 * y1 + theta2 * y2 + u;
    if (mode === "cl") {
      const mem0 = scrU0 - (scrY00 * th1 + scrY01 * th2);
      const mem1 = scrU1 - (scrY01 * th1 + scrY11 * th2);
      out[1] = -gamma1 * y1 * e + kc * gamma1 * yf1 * eps + km * gamma1 * mem0;
      out[2] = -gamma2 * y2 * e + kc * gamma2 * yf2 * eps + km * gamma2 * mem1;
    } else {
      // Memory-only DREM with normalized determinant weight
      const det = scrY00 * scrY11 - scrY01 * scrY01;
      const adjU1 = scrY11 * scrU0 - scrY01 * scrU1;
      const adjU2 = -scrY01 * scrU0 + scrY00 * scrU1;
      const weight = det / (1 + det * det);
      out[1] = kDrem * gamma1 * weight * (adjU1 - det * th1);
      out[2] = kDrem * gamma2 * weight * (adjU2 - det * th2);
    }
    out[3] = -beta * yf1 + beta * y1;
    out[4] = -beta * yf2 + beta * y2;
    out[5] = -beta * uf1 + beta * (-u - beta * x);
  };

  for (let step = 1; ; step++) {
    const tNext = Math.min(endTime, step * DT_STACK);
    if (tNext <= tCur) break;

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
      throw new Error(`DREM/CL simulation (${mode}) produced a non-finite state.`);
    }
    if (Math.max(Math.abs(state[0]), Math.abs(state[1]), Math.abs(state[2])) >= LIMIT) {
      samples.push({ time: tCur, state: [...state] });
      stopped = true;
      break;
    }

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
    } else {
      const [curMinEig] = sym2x2Eigenvalues(scrY00, scrY01, scrY11);
      let chosen = -1;
      if (curMinEig >= minEig) {
        for (let j = 0; j < N; j++) {
          const oy1 = yf1Data[j];
          const oy2 = yf2Data[j];
          const [l1] = sym2x2Eigenvalues(
            scrY00 - oy1 * oy1 + yf1Sq,
            scrY01 - oy1 * oy2 + yf12,
            scrY11 - oy2 * oy2 + yf2Sq
          );
          if (l1 >= minEig) {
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
            l1 >= minEig ||
            (curMinEig > ZERO_EIG_SQ && l1 >= eigImprove * curMinEig) ||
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
      }
    }

    samples.push({ time: tCur, state: [...state] });
    if (tCur >= endTime) break;
  }

  return { samples, stopped };
}

export function simulateDremAdaptive(params = DEFAULT_PARAMS) {
  const cl = runStackController(params, "cl");
  const drem = runStackController(params, "drem");
  return { cl, drem };
}

function metricsFor(label, result, params) {
  const { samples, stopped } = result;
  let maxInc1 = 0;
  let maxInc2 = 0;
  for (let i = 1; i < samples.length; i++) {
    const d1 = Math.abs(params.theta1 - samples[i].state[1]) - Math.abs(params.theta1 - samples[i - 1].state[1]);
    const d2 = Math.abs(params.theta2 - samples[i].state[2]) - Math.abs(params.theta2 - samples[i - 1].state[2]);
    if (d1 > maxInc1) maxInc1 = d1;
    if (d2 > maxInc2) maxInc2 = d2;
  }
  const last = samples[samples.length - 1];
  const e1 = Math.abs(params.theta1 - last.state[1]);
  const e2 = Math.abs(params.theta2 - last.state[2]);
  const finalE = Math.abs(referenceAt(last.time, params.refType).xd - last.state[0]);
  return { label, maxInc1, maxInc2, e1, e2, finalE, stopped, endTime: last.time };
}

export function formatDremCsv(params, cl, drem) {
  const header =
    "time_seconds,x_desired,theta_tilde_1_cl,theta_tilde_2_cl,theta_tilde_1_drem,theta_tilde_2_drem,e_abs_cl,e_abs_drem";
  const dt = 0.05;
  const maxT = params.endTime;
  const lines = [];
  for (let i = 0; ; i++) {
    const t = Math.min(maxT, i * dt);
    const { xd } = referenceAt(t, params.refType);
    const xCl = interpolateAt(cl.samples, t, 0);
    const xD = interpolateAt(drem.samples, t, 0);
    const t1Cl = Math.abs(params.theta1 - interpolateAt(cl.samples, t, 1));
    const t2Cl = Math.abs(params.theta2 - interpolateAt(cl.samples, t, 2));
    const t1D = Math.abs(params.theta1 - interpolateAt(drem.samples, t, 1));
    const t2D = Math.abs(params.theta2 - interpolateAt(drem.samples, t, 2));
    lines.push([t.toFixed(4), xd, t1Cl, t2Cl, t1D, t2D, Math.abs(xd - xCl), Math.abs(xd - xD)].join(","));
    if (t >= maxT) break;
  }
  return [header, ...lines, ""].join("\r\n");
}

export function buildViewModel(params = DEFAULT_PARAMS) {
  const { cl, drem } = simulateDremAdaptive(params);
  const mCl = metricsFor("Concurrent learning", cl, params);
  const mDrem = metricsFor("Memory-only DREM", drem, params);
  const yScale = params.logScale === false ? "linear" : "log";
  const refLabel = params.refType === "const" ? "x_d = 1" : "x_d = sin(t)";

  const status =
    `Reference ${refLabel}, gamma = [${params.gamma1}, ${params.gamma2}], k_d = ${params.kDrem}. ` +
    `Max upward step in (|theta_tilde_1|, |theta_tilde_2|): ` +
    `CL = (${mCl.maxInc1.toFixed(3)}, ${mCl.maxInc2.toFixed(3)}), ` +
    `DREM = (${mDrem.maxInc1.toExponential(1)}, ${mDrem.maxInc2.toExponential(1)}).`;

  return {
    status,
    tableCaption:
      "Comparison of Algorithm 1 concurrent learning (coupled) and memory-only DREM (decoupled scalar updates).",
    tableRows: [mCl, mDrem].map((m) => [
      m.stopped ? `${m.label} (cutoff ${m.endTime.toFixed(1)}s)` : m.label,
      m.maxInc1.toExponential(2),
      m.maxInc2.toExponential(2),
      m.e1.toExponential(2),
      m.e2.toExponential(2),
      m.finalE.toExponential(2),
    ]),
    csv: formatDremCsv(params, cl, drem),
    csvFilename: "drem-vs-cl.csv",
    plots: [
      {
        title: "Component error |theta_tilde_1(t)|",
        yLabel: "|theta_tilde_1|",
        yScale,
        logFloor: 1e-6,
        endTime: params.endTime,
        series: [
          {
            name: "Concurrent learning (CL)",
            color: PALETTE.blue,
            points: cl.samples.map((s) => ({ t: s.time, y: Math.abs(params.theta1 - s.state[1]) })),
          },
          {
            name: "Memory-only DREM",
            color: PALETTE.orange,
            points: drem.samples.map((s) => ({ t: s.time, y: Math.abs(params.theta1 - s.state[1]) })),
          },
        ],
      },
      {
        title: "Component error |theta_tilde_2(t)|",
        yLabel: "|theta_tilde_2|",
        yScale,
        logFloor: 1e-6,
        endTime: params.endTime,
        series: [
          {
            name: "Concurrent learning (CL)",
            color: PALETTE.blue,
            points: cl.samples.map((s) => ({ t: s.time, y: Math.abs(params.theta2 - s.state[2]) })),
          },
          {
            name: "Memory-only DREM",
            color: PALETTE.orange,
            points: drem.samples.map((s) => ({ t: s.time, y: Math.abs(params.theta2 - s.state[2]) })),
          },
        ],
      },
      {
        title: "Tracking error |e(t)| = |x_d(t) - x(t)|",
        yLabel: "|e(t)|",
        yScale,
        logFloor: 1e-6,
        endTime: params.endTime,
        series: [
          {
            name: "Concurrent learning (CL)",
            color: PALETTE.blue,
            points: cl.samples.map((s) => ({
              t: s.time,
              y: Math.abs(referenceAt(s.time, params.refType).xd - s.state[0]),
            })),
          },
          {
            name: "Memory-only DREM",
            color: PALETTE.orange,
            points: drem.samples.map((s) => ({
              t: s.time,
              y: Math.abs(referenceAt(s.time, params.refType).xd - s.state[0]),
            })),
          },
        ],
      },
    ],
  };
}

if (typeof document !== "undefined") {
  mountSimulation({
    rootId: "drem-adaptive-demo",
    initialState: {
      kc: DEFAULT_PARAMS.kc,
      beta: DEFAULT_PARAMS.beta,
      k: DEFAULT_PARAMS.k,
      stackSize: DEFAULT_PARAMS.stackSize,
      minEig: DEFAULT_PARAMS.minEig,
      eigImprove: DEFAULT_PARAMS.eigImprove,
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
          { value: "const", label: "Constant: x_d(t) = 1" },
          { value: "sin", label: "Sinusoid: x_d(t) = sin(t)" },
        ],
      },
      { key: "gamma1", label: "Gain gamma_1 (for theta_1)", type: "range", min: 5, max: 100, step: 5, default: DEFAULT_PARAMS.gamma1 },
      { key: "gamma2", label: "Gain gamma_2 (for theta_2)", type: "range", min: 5, max: 100, step: 5, default: DEFAULT_PARAMS.gamma2 },
      { key: "kDrem", label: "DREM scaling k_d", type: "range", min: 20, max: 400, step: 20, default: DEFAULT_PARAMS.kDrem },
      { key: "km", label: "CL memory gain k_m", type: "range", min: 1, max: 30, step: 1, default: DEFAULT_PARAMS.km },
      { key: "logScale", label: "Log scale y-axis", type: "checkbox", default: DEFAULT_PARAMS.logScale },
    ],
    presets: [
      { label: "Equal gains (gamma = [50, 50])", values: { ...DEFAULT_PARAMS } },
      { label: "Decoupled tuning (gamma = [100, 10])", values: { ...DEFAULT_PARAMS, gamma1: 100, gamma2: 10 } },
      { label: "Sinusoidal reference (x_d = sin t)", values: { ...DEFAULT_PARAMS, refType: "sin" } },
    ],
    tableColumns: [
      "Controller",
      "Max inc |theta_tilde_1|",
      "Max inc |theta_tilde_2|",
      "Final |theta_tilde_1|",
      "Final |theta_tilde_2|",
      "Final |e|",
    ],
    csvNote: "The CSV samples component parameter errors and tracking error on a uniform 0.05-second grid.",
    run: buildViewModel,
  });
}
