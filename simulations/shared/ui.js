import { renderPlotSvg } from "./svg.js";

function formatNumberForStep(value, step) {
  if (!Number.isFinite(step) || step >= 1) return String(Math.round(value));
  const text = String(step);
  const dot = text.indexOf(".");
  const decimals = dot >= 0 ? text.length - dot - 1 : 2;
  return Number(value).toFixed(decimals);
}

export function mountSimulation(config) {
  if (typeof document === "undefined") return;
  const root = document.getElementById(config.rootId);
  if (!root) return;

  const status = root.querySelector(".sim-status");
  const staticFigure = root.querySelector(".sim-static");

  const controlsDiv = document.createElement("div");
  controlsDiv.className = "sim-controls";
  const grid = document.createElement("div");
  grid.className = "sim-control-grid";
  controlsDiv.append(grid);

  const getters = {};
  const setters = {};
  let pendingFrame = null;
  let lastValidParams = {};
  let summaryRows = [];
  let downloadUrl = null;

  function scheduleUpdate() {
    if (pendingFrame !== null) return;
    const raf = typeof requestAnimationFrame === "function"
      ? requestAnimationFrame
      : (fn) => setTimeout(fn, 0);
    pendingFrame = raf(() => {
      pendingFrame = null;
      update();
    });
  }

  for (const c of config.controls || []) {
    const field = document.createElement("div");
    field.className = "sim-field";
    const idBase = `${config.rootId}-${c.key}`;

    if (c.type === "range") {
      const label = document.createElement("label");
      label.htmlFor = idBase;
      label.textContent = c.label;
      field.append(label);

      const pair = document.createElement("div");
      pair.className = "sim-range-pair";

      const range = document.createElement("input");
      range.id = idBase;
      range.type = "range";
      range.min = String(c.min);
      range.max = String(c.max);
      range.step = String(c.step);
      range.value = String(c.default);
      range.setAttribute("aria-describedby", `${idBase}-help`);

      const num = document.createElement("input");
      num.id = `${idBase}-number`;
      num.type = "number";
      num.min = String(c.min);
      num.max = String(c.max);
      num.step = String(c.step);
      num.value = formatNumberForStep(c.default, c.step);
      num.setAttribute("aria-label", `${c.label} (number)`);
      num.setAttribute("aria-describedby", `${idBase}-help`);

      const help = document.createElement("p");
      help.id = `${idBase}-help`;
      help.className = "sim-help";
      help.textContent = c.help || `Range: ${c.min} to ${c.max} (step ${c.step}).`;

      range.addEventListener("input", () => {
        num.value = formatNumberForStep(Number(range.value), c.step);
        num.removeAttribute("aria-invalid");
        scheduleUpdate();
      });

      num.addEventListener("input", () => {
        if (num.value === "" || !num.validity.valid) {
          num.setAttribute("aria-invalid", "true");
          if (status) {
            status.textContent = `Enter a value for ${c.label} from ${c.min} to ${c.max} (step ${c.step}). Plots show the last valid settings.`;
          }
          return;
        }
        num.removeAttribute("aria-invalid");
        range.value = num.value;
        scheduleUpdate();
      });

      pair.append(range, num);
      field.append(pair, help);
      getters[c.key] = () => Number(range.value);
      setters[c.key] = (val) => {
        range.value = String(val);
        num.value = formatNumberForStep(Number(val), c.step);
        num.removeAttribute("aria-invalid");
      };
    } else if (c.type === "select") {
      const label = document.createElement("label");
      label.htmlFor = idBase;
      label.textContent = c.label;
      field.append(label);

      const select = document.createElement("select");
      select.id = idBase;
      for (const opt of c.options || []) {
        const option = document.createElement("option");
        option.value = opt.value;
        option.textContent = opt.label;
        if (opt.value === c.default) option.selected = true;
        select.append(option);
      }
      select.addEventListener("change", () => scheduleUpdate());
      field.append(select);
      if (c.help) {
        const help = document.createElement("p");
        help.className = "sim-help";
        help.textContent = c.help;
        field.append(help);
      }
      getters[c.key] = () => select.value;
      setters[c.key] = (val) => {
        select.value = String(val);
      };
    } else if (c.type === "checkbox") {
      const label = document.createElement("label");
      label.className = "sim-checkbox-label";
      label.htmlFor = idBase;

      const checkbox = document.createElement("input");
      checkbox.id = idBase;
      checkbox.type = "checkbox";
      checkbox.checked = Boolean(c.default);
      checkbox.addEventListener("change", () => scheduleUpdate());

      const text = document.createElement("span");
      text.textContent = c.label;

      label.append(checkbox, text);
      field.append(label);
      if (c.help) {
        const help = document.createElement("p");
        help.className = "sim-help";
        help.textContent = c.help;
        field.append(help);
      }
      getters[c.key] = () => checkbox.checked;
      setters[c.key] = (val) => {
        checkbox.checked = Boolean(val);
      };
    }

    grid.append(field);
  }

  // Hidden/non-control state (e.g. randomized plant parameters)
  const extraState = { ...(config.initialState || {}) };

  function getParams() {
    const params = { ...extraState };
    for (const [key, getter] of Object.entries(getters)) {
      params[key] = getter();
    }
    return params;
  }

  function applyValues(values) {
    for (const [key, val] of Object.entries(values || {})) {
      if (setters[key]) setters[key](val);
      else extraState[key] = val;
    }
  }

  if ((config.presets && config.presets.length > 0) || config.randomize) {
    const presetRow = document.createElement("div");
    presetRow.className = "sim-presets";

    for (const preset of config.presets || []) {
      const btn = document.createElement("button");
      btn.type = "button";
      btn.className = "btn btn-outline-primary";
      btn.textContent = preset.label;
      btn.addEventListener("click", () => {
        applyValues(preset.values);
        update();
      });
      presetRow.append(btn);
    }

    if (config.randomize) {
      const randBtn = document.createElement("button");
      randBtn.type = "button";
      randBtn.className = "btn btn-outline-primary";
      randBtn.textContent = config.randomize.label || "Randomize";
      randBtn.addEventListener("click", () => {
        applyValues(config.randomize.generate(getParams()));
        update();
      });
      presetRow.append(randBtn);
    }

    controlsDiv.append(presetRow);
  }

  const plotsDiv = document.createElement("div");
  plotsDiv.className = "sim-plots";

  const dataDetails = document.createElement("details");
  dataDetails.className = "sim-data";
  dataDetails.hidden = true;
  const dataSummary = document.createElement("summary");
  dataSummary.textContent = "View simulation summary table";
  const tableScroll = document.createElement("div");
  tableScroll.className = "sim-table-scroll";
  tableScroll.setAttribute("role", "region");
  tableScroll.setAttribute("aria-label", "Scrollable simulation summary table");
  tableScroll.tabIndex = 0;

  const table = document.createElement("table");
  const captionEl = document.createElement("caption");
  const thead = document.createElement("thead");
  const headerRow = document.createElement("tr");
  for (const col of config.tableColumns || []) {
    const th = document.createElement("th");
    th.scope = "col";
    th.textContent = col;
    headerRow.append(th);
  }
  thead.append(headerRow);
  const tbody = document.createElement("tbody");
  table.append(captionEl, thead, tbody);
  tableScroll.append(table);
  dataDetails.append(dataSummary, tableScroll);

  const downloadContainer = document.createElement("div");
  downloadContainer.className = "sim-download-container";
  downloadContainer.hidden = true;
  const downloadNote = document.createElement("p");
  downloadNote.textContent = config.csvNote || "The CSV contains the simulated trajectory data.";
  const downloadLink = document.createElement("a");
  downloadLink.className = "btn btn-outline-primary sim-download no-external";
  downloadLink.setAttribute("download", "");
  downloadLink.textContent = "Download data (CSV)";
  downloadContainer.append(downloadNote, downloadLink);

  if (status) {
    root.insertBefore(controlsDiv, status);
  } else {
    root.prepend(controlsDiv);
  }
  root.append(plotsDiv, dataDetails, downloadContainer);

  function renderTable() {
    const frag = document.createDocumentFragment();
    for (const rowCells of summaryRows) {
      const tr = document.createElement("tr");
      rowCells.forEach((val, idx) => {
        const cell = document.createElement(idx === 0 ? "th" : "td");
        if (idx === 0) cell.scope = "row";
        cell.textContent = String(val);
        tr.append(cell);
      });
      frag.append(tr);
    }
    tbody.replaceChildren(frag);
  }

  dataDetails.addEventListener("toggle", () => {
    if (dataDetails.open) renderTable();
  });

  function update() {
    const params = getParams();
    try {
      const result = config.run(params);
      lastValidParams = params;
      summaryRows = result.tableRows || [];
      captionEl.textContent = result.tableCaption || "";

      if (status) status.textContent = result.status;

      plotsDiv.replaceChildren();
      for (const plotSpec of result.plots || []) {
        const figure = document.createElement("figure");
        figure.className = "sim-plot";
        const figcaption = document.createElement("figcaption");
        figcaption.textContent = `${plotSpec.title}: ${plotSpec.series.map((s) => s.name).join("; ")}.`;
        figure.append(figcaption);

        const scroll = document.createElement("div");
        scroll.className = "sim-plot-scroll";
        scroll.setAttribute("role", "region");
        scroll.setAttribute("aria-label", `Scrollable ${plotSpec.title.toLowerCase()} chart`);
        scroll.tabIndex = 0;
        scroll.innerHTML = renderPlotSvg(plotSpec);
        figure.append(scroll);
        plotsDiv.append(figure);
      }

      if (result.csv && typeof Blob !== "undefined" && typeof URL !== "undefined") {
        const url = URL.createObjectURL(new Blob([result.csv], { type: "text/csv;charset=utf-8" }));
        if (downloadUrl) URL.revokeObjectURL(downloadUrl);
        downloadUrl = url;
        downloadLink.href = url;
        downloadLink.download = result.csvFilename || `${config.rootId}.csv`;
        downloadContainer.hidden = false;
      }

      if (staticFigure) staticFigure.hidden = true;
      dataDetails.hidden = summaryRows.length === 0;
      if (dataDetails.open) renderTable();
    } catch (error) {
      if (typeof console !== "undefined") {
        console.error(`Simulation ${config.rootId} failed:`, error);
      }
      plotsDiv.replaceChildren();
      summaryRows = [];
      tbody.replaceChildren();
      dataDetails.hidden = true;
      downloadContainer.hidden = true;
      if (downloadUrl && typeof URL !== "undefined") URL.revokeObjectURL(downloadUrl);
      downloadUrl = null;
      downloadLink.removeAttribute("href");
      if (staticFigure) staticFigure.hidden = false;
      if (status) {
        status.textContent = `Simulation failed: ${error instanceof Error ? error.message : String(error)}`;
      }
      void lastValidParams;
    }
  }

  update();
}
