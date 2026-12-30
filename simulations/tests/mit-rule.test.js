import { formatCsv, summarize } from "../mit-rule/simulation.js";

export function runMitRuleTests() {
  const samples = [
    { time: 0, state: [0, 0, 0, 0, 0, 0] },
    { time: 1, state: [2, 0, 1, 2, 3, 4] },
    { time: 4, state: [1, 0, 1, 2, 3, 4] },
    { time: 8, state: [2, 0, 1, 2, 3, 4] },
    { time: 9, state: [3, 0, 1, 2, 3, 4] },
  ];
  const summary = summarize(samples, true);
  if (summary.length !== 4 || summary[0].event !== "Start" ||
      summary[1].event !== "Reference switch" || summary[2].event !== "Reference switch" ||
      summary[3].event !== "Maximum sampled absolute tracking error; Cutoff") {
    throw new Error("The summary must combine coincident events and retain both switches.");
  }

  const lines = formatCsv(80, samples).trimEnd().split("\r\n");
  if (lines.length !== samples.length + 1 ||
      lines[0] !== "time_seconds,gain_k,reference_input,plant_output_y,desired_output_y_m,tracking_error_e,parameter_theta_r,parameter_theta_y,filter_phi_r,filter_phi_y" ||
      lines[3] !== "4,80,-1,1,0,1,1,2,3,4" ||
      lines[4] !== "8,80,1,2,0,2,1,2,3,4") {
    throw new Error("The CSV must include every sample, the gain, and the correct reference.");
  }
}
