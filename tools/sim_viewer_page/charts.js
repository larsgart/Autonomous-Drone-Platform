// Time charts of one recording, with a shared playhead and hover line, and a
// table of every value at the playhead.

const PLOT = { left: 34, right: 8, top: 8, bottom: 16 }; // px around the plot area

function chartDefinitions(motorNames, motorColors) {
  const speed = direction => VELOCITIES.map(({ prefix, ...series }) => ({ ...series, column: `${prefix}_${direction}` }));
  // `min` pins the axis start; `span` is the least range the axis covers.
  return [
    {
      title: "Tilt", unit: "°", min: 0, span: 10,
      series: [
        { column: "tilt", name: "Actual", color: "--actual" },
        { column: "want_tilt", name: "Wanted", color: "--ink-soft", dashed: true },
      ],
    },
    { title: "Height", unit: "m", min: 0, span: 2, series: [{ column: "y", name: "Height", color: "--actual" }] },
    { title: "Forward speed", unit: "m/s", span: 1, series: speed("fwd") },
    { title: "Rightward speed", unit: "m/s", span: 1, series: speed("right") },
    { title: "Climb speed", unit: "m/s", span: 1, series: speed("up") },
    {
      title: "Motor output", unit: "%", min: 0, span: 50,
      series: motorNames.map((name, i) => ({
        column: `m${i}`, name: name[0].toUpperCase() + name.slice(1), color: motorColors[i],
      })),
    },
  ];
}

/** Values shown only in the table. */
function tableOnlyDefinitions(motorNames) {
  const series = motorNames.map((name, i) => ({ column: `rpm${i}`, name, decimals: 0 }));
  return [{ title: "Prop speed", unit: "rpm", series }];
}

/** Axis from round numbers that covers `values`. */
function axisFor(values, { min, span }) {
  let low = values.reduce((a, b) => Math.min(a, b), min ?? Infinity);
  let high = values.reduce((a, b) => Math.max(a, b), -Infinity);
  if (high - low < span) {
    if (min === undefined) low = (low + high - span) / 2;
    high = low + span;
  }
  const rawStep = (high - low) / 3;
  const power = 10 ** Math.floor(Math.log10(rawStep));
  const step = [1, 2, 5, 10].find(factor => factor * power >= rawStep) * power;
  return {
    low: Math.floor(low / step + 1e-9) * step,
    high: Math.ceil(high / step - 1e-9) * step,
    step,
  };
}

class Chart {
  constructor(parent, definition, { onHover, onSeek }) {
    Object.assign(this, definition);
    const section = addElement(parent, "section", "", "chart");
    const heading = `${this.title} (${this.unit})`;
    addElement(section, "h3", heading);
    if (this.series.length > 1) this.#addLegend(section);
    this.canvas = addElement(section, "canvas");
    this.canvas.setAttribute("aria-label", heading);
    this.tooltip = addElement(section, "div", "", "tooltip");
    this.tooltip.hidden = true;
    this.#listen(onHover, onSeek);
  }

  #addLegend(section) {
    const legend = addElement(section, "div", "", "legend");
    for (const series of this.series) {
      const entry = addElement(legend, "span");
      addSeriesKey(entry, series);
      entry.append(series.name);
    }
  }

  #listen(onHover, onSeek) {
    this.canvas.addEventListener("pointerdown", event => onSeek(this.#timeAt(event)));
    this.canvas.addEventListener("pointermove", event => {
      const time = this.#timeAt(event);
      const index = this.recording.indexAt(time);
      if (event.buttons) onSeek(time);
      this.#showTooltip(index, event);
      onHover(index);
    });
    this.canvas.addEventListener("pointerleave", () => {
      this.tooltip.hidden = true;
      onHover(null);
    });
  }

  #timeAt(event) {
    const box = this.canvas.getBoundingClientRect();
    const fraction = (event.clientX - box.left - PLOT.left) / (box.width - PLOT.left - PLOT.right);
    return clamp(fraction, 0, 1) * this.recording.duration;
  }

  #showTooltip(index, event) {
    const { tooltip, canvas, recording } = this;
    tooltip.replaceChildren();
    addElement(tooltip, "div", `${recording.times[index].toFixed(2)} s`);
    for (const series of this.series) {
      const row = addElement(tooltip, "div");
      addSeriesKey(row, series);
      addElement(row, "b", recording.columns[series.column][index].toFixed(2));
      row.append(series.name);
    }
    tooltip.hidden = false;
    const box = canvas.getBoundingClientRect();
    const x = event.clientX - box.left;
    const left = x > box.width / 2 ? x - tooltip.offsetWidth - 12 : x + 12;
    tooltip.style.left = `${left}px`;
    tooltip.style.top = `${canvas.offsetTop + 4}px`;
  }

  load(recording) {
    this.recording = recording;
    this.tooltip.hidden = true;
    this.axis = axisFor(this.series.flatMap(series => recording.columns[series.column]), this);
  }

  draw(time, hoverIndex) {
    const { ctx, width, height } = prepareCanvas(this.canvas);
    const { recording, axis } = this;
    const right = width - PLOT.right, bottom = height - PLOT.bottom;
    const toX = t => PLOT.left + t / recording.duration * (right - PLOT.left);
    const toY = value => bottom - (value - axis.low) / (axis.high - axis.low) * (bottom - PLOT.top);
    const verticalLine = (t, color, lineWidth) =>
      strokePath(ctx, [[toX(t), PLOT.top], [toX(t), bottom]], { strokeStyle: themeColor(color), lineWidth });

    ctx.font = "11px system-ui";
    ctx.fillStyle = themeColor("--ink-soft");
    this.#drawAxis(ctx, toY, right);
    ctx.textBaseline = "alphabetic";
    ctx.textAlign = "left";
    ctx.fillText("0 s", PLOT.left, height - 3);
    ctx.textAlign = "right";
    ctx.fillText(`${recording.duration.toFixed(1)} s`, right, height - 3);

    for (const event of recording.events) verticalLine(event.t, "--axis", 1);
    const dashedFirst = [...this.series].sort((a, b) => Boolean(b.dashed) - Boolean(a.dashed));
    for (const { column, color, dashed } of dashedFirst) {
      const points = recording.columns[column].map((value, i) => [toX(recording.times[i]), toY(value)]);
      const style = { strokeStyle: themeColor(color), lineWidth: dashed ? 1.5 : 2, lineJoin: "round" };
      strokePath(ctx, points, style, dashed ? [6, 4] : []);
    }
    verticalLine(time, "--ink", 1.5);
    if (hoverIndex !== null) verticalLine(recording.times[hoverIndex], "--ink-soft", 1);
  }

  #drawAxis(ctx, toY, right) {
    const { low, high, step } = this.axis;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (let i = 0; i <= Math.round((high - low) / step); i++) {
      const value = low + i * step;
      const color = themeColor(Math.abs(value) < 1e-9 ? "--axis" : "--grid");
      strokePath(ctx, [[PLOT.left, toY(value)], [right, toY(value)]], { strokeStyle: color, lineWidth: 1 });
      ctx.fillText(String(Number(value.toFixed(2))), PLOT.left - 5, toY(value));
    }
  }
}

function strokePath(ctx, points, style, dash = []) {
  Object.assign(ctx, style);
  ctx.setLineDash(dash);
  ctx.beginPath();
  for (const point of points) ctx.lineTo(...point);
  ctx.stroke();
  ctx.setLineDash([]);
}

class ValueTable {
  constructor(parent, definitions) {
    const section = addElement(parent, "section");
    addElement(section, "h3", "Values at this moment");
    const table = addElement(section, "table");
    this.cells = definitions.flatMap(({ title, unit, series }) => series.map(({ column, name, decimals = 2 }) => {
      const row = addElement(table, "tr");
      addElement(row, "td", series.length > 1 ? `${title}, ${name.toLowerCase()}` : name);
      return { column, decimals, suffix: unit === "°" ? unit : ` ${unit}`, element: addElement(row, "td") };
    }));
  }

  draw(sample) {
    for (const { column, decimals, suffix, element } of this.cells) {
      element.textContent = sample[column].toFixed(decimals) + suffix;
    }
  }
}

class ChartPanel {
  constructor(parent, { motorNames, motorColors, onChange, onSeek }) {
    const definitions = chartDefinitions(motorNames, motorColors);
    const onHover = index => {
      this.hoverIndex = index;
      onChange();
    };
    this.parent = parent;
    this.hoverIndex = null;
    this.charts = definitions.map(definition => new Chart(parent, definition, { onHover, onSeek }));
    this.table = new ValueTable(parent, [...definitions, ...tableOnlyDefinitions(motorNames)]);
  }

  load(recording) {
    this.hoverIndex = null;
    for (const chart of this.charts) chart.load(recording);
  }

  draw(time, sample) {
    if (this.parent.hidden) return;
    for (const chart of this.charts) chart.draw(time, this.hoverIndex);
    this.table.draw(sample);
  }
}
