import { integrateTrajectory } from "../shared/simulation.js";
import { PALETTE } from "../shared/svg.js";
import { mountSimulation } from "../shared/ui.js";

const switches = [4, 8, 12, 16, 20, 24, 28];
const duration = 30;
const limit = 100;

export const DEFAULT_PARAMS = {
  k: 1,
};

function derivative(state, reference, k) {
  const [y, ym, thetaR, thetaY, phiR, phiY] = state;
  const error = y - ym;
  return [
    -0.5 * y + thetaR * reference - thetaY * y,
    -ym + reference,
    -k * error * phiR,
    k * error * phiY,
    -phiR + reference,
    -phiY + y,
  ];
}

export function simulateMitRule(k = DEFAULT_PARAMS.k) {
  const result = integrateTrajectory({
    initialState: [0, 0, 0, 0, 0, 0],
    endTime: duration,
    breakpoints: switches,
    derivative: (_time, state, segment) =>
      derivative(state, segment % 2 === 0 ? 1 : -1, k),
    stopEvent: (_time, state) => Math.max(...state.map(Math.abs)) - limit,
  });
  const maxError = Math.max(
    ...result.samples.map(({ state }) => Math.abs(state[0] - state[1]))
  );
  return { ...result, maxError };
}

export function summarize(samples, stopped) {
  const labels = new Map();
  const add = (index, label) => {
    if (!labels.has(index)) labels.set(index, []);
    labels.get(index).push(label);
  };
  add(0, "Start");
  const last = samples.length - 1;
  switches.filter((time) => time < samples[last].time - 1e-9).forEach((time) => {
    const index = samples.findIndex((sample) => Math.abs(sample.time - time) < 1e-9);
    if (index < 0) throw new Error(`Missing reference switch at ${time} seconds.`);
    add(index, "Reference switch");
  });
  const peak = samples.reduce(
    (best, sample, index) =>
      Math.abs(sample.state[0] - sample.state[1]) >
      Math.abs(samples[best].state[0] - samples[best].state[1])
        ? index
        : best,
    0
  );
  add(peak, "Maximum sampled absolute tracking error");
  add(last, stopped ? "Cutoff" : "End");
  return [...labels.entries()]
    .sort(([a], [b]) => a - b)
    .map(([index, events]) => ({
      ...samples[index],
      event: events.join("; "),
    }));
}

export function formatCsv(k, samples) {
  const header =
    "time_seconds,gain_k,reference_input,plant_output_y,desired_output_y_m,tracking_error_e,parameter_theta_r,parameter_theta_y,filter_phi_r,filter_phi_y";
  const lines = samples.map(({ time, state }) =>
    [
      time,
      k,
      Math.floor(time / 4) % 2 === 0 ? 1 : -1,
      state[0],
      state[1],
      state[0] - state[1],
      state[2],
      state[3],
      state[4],
      state[5],
    ].join(",")
  );
  return [header, ...lines, ""].join("\r\n");
}

export function buildViewModel({ k } = DEFAULT_PARAMS) {
  const result = simulateMitRule(k);
  const { samples, stopped, maxError } = result;
  const last = samples[samples.length - 1];
  const error = last.state[0] - last.state[1];
  const summaryRows = summarize(samples, stopped);

  const status =
    `${stopped ? "Stopped at" : "Completed"} ${last.time.toFixed(2)} seconds. ` +
    `Maximum sampled absolute tracking error: ${maxError.toFixed(2)}; ` +
    `final tracking error: ${error.toFixed(2)}; ` +
    `final theta_r: ${last.state[2].toFixed(2)}; final theta_y: ${last.state[3].toFixed(2)}.` +
    (stopped
      ? " A state or parameter reached the magnitude limit of 100. This is not a proof of instability."
      : "");

  return {
    status,
    tableCaption:
      "Start, reference switches, maximum sampled absolute tracking error, and end of the simulation. Values are rounded to six decimal places.",
    tableRows: summaryRows.map(({ event, time, state }) => [
      event,
      time.toFixed(6),
      state[0].toFixed(6),
      state[1].toFixed(6),
      (state[0] - state[1]).toFixed(6),
      state[2].toFixed(6),
      state[3].toFixed(6),
    ]),
    csv: formatCsv(k, samples),
    csvFilename: `mit-rule-k-${k.toFixed(1)}.csv`,
    plots: [
      {
        title: "Output",
        yLabel: "Output",
        endTime: last.time || duration,
        series: [
          {
            name: "plant output y",
            color: PALETTE.blue,
            points: samples.map((s) => ({ t: s.time, y: s.state[0] })),
          },
          {
            name: "desired output y_m",
            color: PALETTE.orange,
            dash: "8 5",
            points: samples.map((s) => ({ t: s.time, y: s.state[1] })),
          },
        ],
      },
      {
        title: "Tracking error",
        yLabel: "Error e",
        endTime: last.time || duration,
        series: [
          {
            name: "e = y - y_m",
            color: PALETTE.blue,
            points: samples.map((s) => ({ t: s.time, y: s.state[0] - s.state[1] })),
          },
        ],
      },
      {
        title: "Estimated parameters",
        yLabel: "Parameter value",
        endTime: last.time || duration,
        series: [
          {
            name: "theta_r",
            color: PALETTE.blue,
            points: samples.map((s) => ({ t: s.time, y: s.state[2] })),
          },
          {
            name: "theta_y",
            color: PALETTE.orange,
            dash: "8 5",
            points: samples.map((s) => ({ t: s.time, y: s.state[3] })),
          },
        ],
      },
    ],
  };
}

if (typeof document !== "undefined") {
  mountSimulation({
    rootId: "mit-rule-demo",
    controls: [
      {
        key: "k",
        label: "Adaptation gain k",
        type: "range",
        min: 0.1,
        max: 100,
        step: 0.1,
        default: DEFAULT_PARAMS.k,
        help: "Enter a value from 0.1 to 100 in increments of 0.1, or use a preset.",
      },
    ],
    presets: [
      { label: "Good tracking (k = 1)", values: { k: 1 } },
      { label: "Large excursion (k = 80)", values: { k: 80 } },
    ],
    tableColumns: [
      "Event",
      "Time (seconds)",
      "Plant output y",
      "Desired output y_m",
      "Tracking error e",
      "Parameter theta_r",
      "Parameter theta_y",
    ],
    csvNote: "The CSV contains all accepted integration steps, including the filter states.",
    run: buildViewModel,
  });
}
