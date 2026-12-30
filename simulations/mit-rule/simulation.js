import { integrateTrajectory } from "../shared/simulation.js";

(() => {

  const demo = document.getElementById("mit-rule-demo");
  if (!demo) return;

  const controls = document.getElementById("mit-rule-controls");
  const gain = document.getElementById("mit-rule-gain");
  const gainNumber = document.getElementById("mit-rule-gain-number");
  const status = document.getElementById("mit-rule-status");
  const staticFigure = document.getElementById("mit-rule-static");
  const plots = document.getElementById("mit-rule-plots");
  const dataDetails = document.getElementById("mit-rule-data");
  const dataRows = document.getElementById("mit-rule-data-rows");
  const duration = 30;
  const limit = 100;
  const svgNS = "http://www.w3.org/2000/svg";
  let currentSamples = [];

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

  function simulate(k) {
    const result = integrateTrajectory({
      initialState: [0, 0, 0, 0, 0, 0],
      endTime: duration,
      breakpoints: [4, 8, 12, 16, 20, 24, 28],
      derivative: (_time, state, segment) =>
        derivative(state, segment % 2 === 0 ? 1 : -1, k),
      stopEvent: (_time, state) => Math.max(...state.map(Math.abs)) - limit,
    });
    const maxError = Math.max(...result.samples.map(({ state }) =>
      Math.abs(state[0] - state[1])
    ));
    return { ...result, maxError };
  }

  function svgElement(tag, attributes = {}, text = "") {
    const element = document.createElementNS(svgNS, tag);
    for (const [name, value] of Object.entries(attributes)) {
      element.setAttribute(name, String(value));
    }
    if (text) element.textContent = text;
    return element;
  }

  function drawPlot(title, series, samples) {
    const container = document.createElement("figure");
    container.className = "mit-rule-plot";
    const caption = document.createElement("figcaption");
    caption.textContent = `${title}: ${series.map((item) => item.name).join("; ")}.`;
    container.append(caption);

    const svg = svgElement("svg", {
      viewBox: "0 0 700 230",
      role: "img",
      "aria-label": `${title} over time. ${series.map((item) => item.name).join("; ")}.`,
    });
    const left = 60;
    const right = 685;
    const top = 20;
    const bottom = 185;
    const endTime = samples[samples.length - 1].time || duration;
    const values = samples.flatMap((sample) => series.map((item) => item.value(sample.state)));
    let low = Math.min(0, ...values);
    let high = Math.max(0, ...values);
    const padding = Math.max((high - low) * 0.08, 0.1);
    low -= padding;
    high += padding;
    const x = (time) => left + (time / endTime) * (right - left);
    const y = (value) => bottom - ((value - low) / (high - low)) * (bottom - top);

    for (let i = 0; i <= 4; i++) {
      const value = low + (high - low) * i / 4;
      const position = y(value);
      svg.append(svgElement("line", {
        x1: left, y1: position, x2: right, y2: position, stroke: "#d8dce0",
      }));
      svg.append(svgElement("text", {
        x: left - 7, y: position + 4, "text-anchor": "end",
        "font-size": 12, fill: "#212529",
      }, value.toFixed(1)));
    }
    for (let i = 0; i <= 4; i++) {
      const time = endTime * i / 4;
      svg.append(svgElement("text", {
        x: x(time), y: bottom + 19, "text-anchor": "middle",
        "font-size": 12, fill: "#212529",
      }, time.toFixed(1)));
    }
    svg.append(svgElement("text", {
      x: (left + right) / 2, y: 224, "text-anchor": "middle",
      "font-size": 13, fill: "#212529",
    }, "Time (seconds)"));

    series.forEach((item) => {
      const points = samples.map((sample) =>
        `${x(sample.time).toFixed(2)},${y(item.value(sample.state)).toFixed(2)}`
      ).join(" ");
      svg.append(svgElement("polyline", {
        points, fill: "none", stroke: item.color, "stroke-width": 2.5,
        "stroke-dasharray": item.dash || "none",
      }));
    });
    const scroll = document.createElement("div");
    scroll.className = "mit-rule-plot-scroll";
    scroll.setAttribute("role", "region");
    scroll.setAttribute("aria-label", `Scrollable ${title.toLowerCase()} chart`);
    scroll.tabIndex = 0;
    scroll.append(svg);
    container.append(scroll);
    plots.append(container);
  }

  function updateTable() {
    const rows = document.createDocumentFragment();
    currentSamples.forEach(({ time, state }) => {
      const row = document.createElement("tr");
      [time, state[0], state[1], state[0] - state[1], state[2], state[3]]
        .forEach((value) => {
          const cell = document.createElement("td");
          cell.textContent = value.toFixed(6);
          row.append(cell);
        });
      rows.append(row);
    });
    dataRows.replaceChildren(rows);
  }

  function update({ syncNumber = true } = {}) {
    const k = Number(gain.value);
    if (syncNumber) gainNumber.value = k.toFixed(1);
    gainNumber.removeAttribute("aria-invalid");
    try {
      const result = simulate(k);
      const last = result.samples[result.samples.length - 1];
      const error = last.state[0] - last.state[1];
      currentSamples = result.samples;
      status.textContent = `${result.stopped ? "Stopped at" : "Completed"} ${last.time.toFixed(2)} seconds. ` +
        `Maximum sampled absolute tracking error: ${result.maxError.toFixed(2)}; ` +
        `final tracking error: ${error.toFixed(2)}; ` +
        `final theta_r: ${last.state[2].toFixed(2)}; final theta_y: ${last.state[3].toFixed(2)}. ` +
        (result.stopped ? "A state or parameter reached the magnitude limit of 100. This is not a proof of instability." : "");
      plots.replaceChildren();
      drawPlot("Output", [
        { name: "plant output y (solid blue)", color: "#005a9c", value: (s) => s[0] },
        { name: "desired output y_m (dashed orange)", color: "#a44000", dash: "8 5", value: (s) => s[1] },
      ], result.samples);
      drawPlot("Tracking error", [
        { name: "e = y - y_m (solid blue)", color: "#005a9c", value: (s) => s[0] - s[1] },
      ], result.samples);
      drawPlot("Estimated parameters", [
        { name: "theta_r (solid blue)", color: "#005a9c", value: (s) => s[2] },
        { name: "theta_y (dashed orange)", color: "#a44000", dash: "8 5", value: (s) => s[3] },
      ], result.samples);
      staticFigure.hidden = true;
      dataDetails.hidden = false;
      if (dataDetails.open) updateTable();
    } catch (error) {
      console.error("MIT-rule simulation failed:", error);
      plots.replaceChildren();
      currentSamples = [];
      dataRows.replaceChildren();
      dataDetails.hidden = true;
      staticFigure.hidden = false;
      status.textContent = `Simulation failed: ${error instanceof Error ? error.message : String(error)}`;
    }
  }

  gain.addEventListener("input", () => update());
  gainNumber.addEventListener("input", () => {
    if (gainNumber.value === "" || !gainNumber.validity.valid) {
      gainNumber.setAttribute("aria-invalid", "true");
      status.textContent = "Enter a gain from 0.1 to 100 in increments of 0.1. The plots show the last valid gain.";
      return;
    }
    gain.value = gainNumber.value;
    update({ syncNumber: false });
  });
  dataDetails.addEventListener("toggle", () => {
    if (dataDetails.open) updateTable();
  });
  demo.querySelectorAll("[data-gain]").forEach((button) => {
    button.addEventListener("click", () => {
      gain.value = button.dataset.gain;
      update();
    });
  });
  controls.hidden = false;
  update();
})();
