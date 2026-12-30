export const PALETTE = {
  blue: "#005a9c",
  orange: "#b84300",
  green: "#00734f",
  purple: "#7b2cbf",
  slate: "#343a40",
};

const FONT_FAMILY = "system-ui, -apple-system, 'Segoe UI', Roboto, Helvetica, Arial, sans-serif";

function escapeXml(value) {
  return String(value)
    .replaceAll("&", "&amp;")
    .replaceAll("<", "&lt;")
    .replaceAll(">", "&gt;")
    .replaceAll('"', "&quot;")
    .replaceAll("'", "&apos;");
}

export function downsampleSeries(points, maxPoints = 900, transformY = (v) => v) {
  if (!Array.isArray(points) || points.length <= maxPoints || maxPoints < 4) {
    return points;
  }
  const result = [points[0]];
  const interior = points.length - 2;
  const buckets = Math.max(1, Math.floor((maxPoints - 2) / 2));
  const bucketSize = interior / buckets;

  for (let b = 0; b < buckets; b++) {
    const start = 1 + Math.floor(b * bucketSize);
    const end = Math.min(points.length - 1, 1 + Math.floor((b + 1) * bucketSize));
    if (start >= end) continue;
    let minIndex = start;
    let maxIndex = start;
    let minVal = transformY(points[start].y);
    let maxVal = minVal;
    for (let i = start + 1; i < end; i++) {
      const val = transformY(points[i].y);
      if (val < minVal) {
        minVal = val;
        minIndex = i;
      }
      if (val > maxVal) {
        maxVal = val;
        maxIndex = i;
      }
    }
    if (minIndex === maxIndex) {
      result.push(points[minIndex]);
    } else if (minIndex < maxIndex) {
      result.push(points[minIndex], points[maxIndex]);
    } else {
      result.push(points[maxIndex], points[minIndex]);
    }
  }
  result.push(points[points.length - 1]);
  return result;
}

export function formatTick(value, span) {
  if (!Number.isFinite(value)) return "";
  const absSpan = Math.abs(span);
  const absVal = Math.abs(value);
  let normalized = value;
  let text;
  if (absVal >= 1e4 || (absSpan > 0 && absSpan < 1e-3 && absVal !== 0)) {
    text = value.toExponential(1);
  } else {
    let digits = 2;
    if (absSpan >= 40) digits = 0;
    else if (absSpan >= 4) digits = 1;
    else if (absSpan >= 0.4) digits = 2;
    else digits = 3;
    const threshold = 0.5 * Math.pow(10, -digits);
    if (Math.abs(normalized) < threshold) normalized = 0;
    text = normalized.toFixed(digits);
    if (text === "-0" || text === "-0.0" || text === "-0.00" || text === "-0.000") {
      text = text.slice(1);
    }
  }
  return text;
}

function estimateLabelWidth(text, fontSize = 11.5) {
  return String(text).length * fontSize * 0.56 + 34;
}

function layoutLegendRows(series, maxWidth, fontSize = 11.5) {
  const rows = [];
  let current = [];
  let currentWidth = 0;
  const maxPerRow = series.length > 3 ? Math.ceil(series.length / 2) : series.length;
  for (const item of series) {
    const w = estimateLabelWidth(item.name, fontSize);
    if (current.length > 0 && (currentWidth + w > maxWidth || current.length >= maxPerRow)) {
      rows.push(current);
      current = [];
      currentWidth = 0;
    }
    current.push({ item, width: w });
    currentWidth += w + 10;
  }
  if (current.length > 0) rows.push(current);
  return rows;
}

function buildPlotInner({
  title,
  yLabel,
  xLabel = "Time (seconds)",
  endTime,
  series,
  verticalMarkers = [],
  yScale = "linear",
  logFloor = 1e-6,
  width = 700,
  height = 260,
  showTitle = false,
  offsetY = 0,
}) {
  const parts = [];
  const isLog = yScale === "log";
  const safeFloor = Number.isFinite(logFloor) && logFloor > 0 ? logFloor : 1e-6;
  const toLog = (v) => Math.log10(Math.max(Number.isFinite(v) ? v : safeFloor, safeFloor));
  const transformY = isLog ? toLog : (v) => v;

  const legendRows = layoutLegendRows(series, width - 85, 11.5);
  const titleOffset = showTitle ? 22 : 0;
  const legendHeight = legendRows.length * 18 + 6;
  const left = 68;
  const right = width - 18;
  const top = offsetY + titleOffset + legendHeight + 8;
  const bottom = offsetY + height - 42;
  const plotWidth = right - left;
  const plotHeight = bottom - top;

  let maxTime = Number.isFinite(endTime) && endTime > 0 ? endTime : 1;
  let minY = Infinity;
  let maxY = -Infinity;
  for (const item of series) {
    for (const pt of item.points) {
      if (Number.isFinite(pt.t) && pt.t > maxTime) maxTime = pt.t;
      if (Number.isFinite(pt.y)) {
        const ty = transformY(pt.y);
        if (ty < minY) minY = ty;
        if (ty > maxY) maxY = ty;
      }
    }
  }
  if (!Number.isFinite(minY) || !Number.isFinite(maxY)) {
    minY = isLog ? Math.log10(safeFloor) : -1;
    maxY = isLog ? 0 : 1;
  }

  let low;
  let high;
  if (isLog) {
    low = Math.floor(minY);
    high = Math.ceil(maxY);
    if (high <= low) {
      low -= 1;
      high += 1;
    }
  } else {
    const rawSpan = maxY - minY;
    const padding = Math.max(rawSpan * 0.08, 0.05);
    low = minY - padding;
    high = maxY + padding;
    if (minY >= 0 && minY <= rawSpan * 0.15) low = Math.min(low, 0);
    if (maxY <= 0 && -maxY <= rawSpan * 0.15) high = Math.max(high, 0);
  }
  const span = high - low;

  const x = (t) => left + (t / maxTime) * plotWidth;
  const y = (v) => bottom - ((transformY(v) - low) / span) * plotHeight;
  const yFromLog = (lv) => bottom - ((lv - low) / span) * plotHeight;

  if (showTitle && title) {
    parts.push(
      `<text x="${left}" y="${offsetY + 16}" font-family="${FONT_FAMILY}" font-size="13.5" font-weight="600" fill="#212529">${escapeXml(title)}</text>`
    );
  }

  // Inline legend rows
  legendRows.forEach((row, rIdx) => {
    const rowWidth = row.reduce((sum, entry) => sum + entry.width, 0) + (row.length - 1) * 10;
    let cursorX = left + Math.max(0, (plotWidth - rowWidth) / 2);
    const ly = offsetY + titleOffset + 12 + rIdx * 18;
    for (const { item, width: entryWidth } of row) {
      const dashAttr = item.dash && item.dash !== "none" ? ` stroke-dasharray="${escapeXml(item.dash)}"` : "";
      parts.push(
        `<line x1="${cursorX.toFixed(1)}" y1="${ly}" x2="${(cursorX + 20).toFixed(1)}" y2="${ly}" stroke="${escapeXml(item.color)}" stroke-width="${item.strokeWidth || 2.4}"${dashAttr} />`
      );
      parts.push(
        `<text x="${(cursorX + 25).toFixed(1)}" y="${ly + 4}" font-family="${FONT_FAMILY}" font-size="11.5" fill="#212529">${escapeXml(item.name)}</text>`
      );
      cursorX += entryWidth + 10;
    }
  });

  // Grid lines and ticks
  if (isLog) {
    const step = span <= 7 ? 1 : 2;
    if (span <= 6) {
      for (let d = low; d < high; d++) {
        for (const mult of [2, 5]) {
          const py = yFromLog(d + Math.log10(mult));
          parts.push(
            `<line x1="${left}" y1="${py.toFixed(2)}" x2="${right}" y2="${py.toFixed(2)}" stroke="#f3f5f7" stroke-width="1" />`
          );
        }
      }
    }
    for (let d = low; d <= high; d += step) {
      const py = yFromLog(d);
      parts.push(
        `<line x1="${left}" y1="${py.toFixed(2)}" x2="${right}" y2="${py.toFixed(2)}" stroke="#e2e6ea" stroke-width="1" />`
      );
      parts.push(
        `<text x="${left - 8}" y="${(py + 4).toFixed(2)}" text-anchor="end" font-family="${FONT_FAMILY}" font-size="11.5" fill="#212529">10<tspan dy="-4" font-size="8.5">${d}</tspan></text>`
      );
    }
  } else {
    const yTicks = 4;
    for (let i = 0; i <= yTicks; i++) {
      const value = low + (span * i) / yTicks;
      const py = y(value);
      parts.push(
        `<line x1="${left}" y1="${py.toFixed(2)}" x2="${right}" y2="${py.toFixed(2)}" stroke="#e2e6ea" stroke-width="1" />`
      );
      parts.push(
        `<text x="${left - 8}" y="${(py + 4).toFixed(2)}" text-anchor="end" font-family="${FONT_FAMILY}" font-size="11.5" fill="#212529">${escapeXml(formatTick(value, span))}</text>`
      );
    }
  }

  const xTicks = 5;
  for (let i = 0; i <= xTicks; i++) {
    const tVal = (maxTime * i) / xTicks;
    const px = x(tVal);
    parts.push(
      `<line x1="${px.toFixed(2)}" y1="${top}" x2="${px.toFixed(2)}" y2="${bottom}" stroke="#edf0f2" stroke-width="1" />`
    );
    parts.push(
      `<text x="${px.toFixed(2)}" y="${bottom + 18}" text-anchor="middle" font-family="${FONT_FAMILY}" font-size="11.5" fill="#212529">${escapeXml(formatTick(tVal, maxTime))}</text>`
    );
  }

  // Zero axis line (linear mode only)
  if (!isLog && low < 0 && high > 0) {
    const py0 = y(0);
    parts.push(
      `<line x1="${left}" y1="${py0.toFixed(2)}" x2="${right}" y2="${py0.toFixed(2)}" stroke="#adb5bd" stroke-width="1.2" />`
    );
  }

  // Plot frame
  parts.push(
    `<rect x="${left}" y="${top}" width="${plotWidth}" height="${plotHeight}" fill="none" stroke="#ced4da" stroke-width="1" />`
  );

  // Vertical markers
  for (const marker of verticalMarkers) {
    if (!Number.isFinite(marker.time) || marker.time < 0 || marker.time > maxTime) continue;
    const mx = x(marker.time);
    const mColor = marker.color || "#6c757d";
    parts.push(
      `<line x1="${mx.toFixed(2)}" y1="${top}" x2="${mx.toFixed(2)}" y2="${bottom}" stroke="${escapeXml(mColor)}" stroke-width="1.4" stroke-dasharray="4 4" />`
    );
    if (marker.label) {
      const anchor = marker.time > maxTime * 0.7 ? "end" : "start";
      const lx = anchor === "end" ? mx - 5 : mx + 5;
      parts.push(
        `<text x="${lx.toFixed(2)}" y="${top + 13}" text-anchor="${anchor}" font-family="${FONT_FAMILY}" font-size="10.5" fill="${escapeXml(mColor)}">${escapeXml(marker.label)}</text>`
      );
    }
  }

  // Series polylines
  for (const item of series) {
    const sampled = downsampleSeries(item.points, 900, transformY);
    const pts = sampled
      .filter((p) => Number.isFinite(p.t) && Number.isFinite(p.y))
      .map((p) => `${x(p.t).toFixed(2)},${y(p.y).toFixed(2)}`)
      .join(" ");
    if (!pts) continue;
    const dashAttr = item.dash && item.dash !== "none" ? ` stroke-dasharray="${escapeXml(item.dash)}"` : "";
    parts.push(
      `<polyline points="${pts}" fill="none" stroke="${escapeXml(item.color)}" stroke-width="${item.strokeWidth || 2.4}" stroke-linejoin="round" stroke-linecap="round"${dashAttr} />`
    );
  }

  // Axis labels
  if (yLabel) {
    const cy = (top + bottom) / 2;
    parts.push(
      `<text x="16" y="${cy.toFixed(2)}" text-anchor="middle" font-family="${FONT_FAMILY}" font-size="12" fill="#212529" transform="rotate(-90 16 ${cy.toFixed(2)})">${escapeXml(yLabel)}</text>`
    );
  }
  if (xLabel) {
    parts.push(
      `<text x="${((left + right) / 2).toFixed(2)}" y="${offsetY + height - 8}" text-anchor="middle" font-family="${FONT_FAMILY}" font-size="12" fill="#212529">${escapeXml(xLabel)}</text>`
    );
  }

  return parts.join("\n  ");
}

export function renderPlotSvg({
  title,
  yLabel,
  xLabel = "Time (seconds)",
  endTime,
  series,
  verticalMarkers = [],
  yScale = "linear",
  logFloor = 1e-6,
  width = 700,
  height = 260,
}) {
  const legendNames = series.map((item) => item.name).join("; ");
  const scaleLabel = yScale === "log" ? " (log scale)" : "";
  const ariaLabel = `${title}${scaleLabel} over time. ${legendNames}.`;
  const inner = buildPlotInner({
    title,
    yLabel,
    xLabel,
    endTime,
    series,
    verticalMarkers,
    yScale,
    logFloor,
    width,
    height,
    showTitle: false,
    offsetY: 0,
  });
  return [
    `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${width} ${height}" role="img" aria-label="${escapeXml(ariaLabel)}">`,
    `  <rect x="0" y="0" width="${width}" height="${height}" fill="#ffffff" />`,
    `  ${inner}`,
    `</svg>`,
  ].join("\n");
}

export function stackPlotSvgs(svgItems, { width = 700, gap = 14 } = {}) {
  let totalHeight = gap;
  const blocks = [];
  for (const item of svgItems) {
    const h = item.height || 260;
    blocks.push(
      buildPlotInner({
        ...item,
        width,
        height: h,
        showTitle: true,
        offsetY: totalHeight,
      })
    );
    totalHeight += h + gap;
  }
  return [
    `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${width} ${totalHeight}" width="${width}" height="${totalHeight}">`,
    `  <rect x="0" y="0" width="${width}" height="${totalHeight}" fill="#ffffff" />`,
    ...blocks.map((b) => `  ${b}`),
    `</svg>`,
  ].join("\n");
}
