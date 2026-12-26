// Cockpit instruments drawn over the 3D view: a tilt dial and the pilot's sticks.

const DIAL_RANGE = 1.5;          // dial edge, as a multiple of the tilt limit
const INSTRUMENT_PADDING = 8;    // px between the frame and the canvas edge

/** Square instrument face with centre lines. Returns how to place points in [-1, 1]. */
function drawFace(ctx, left, top, size) {
  const center = [left + size / 2, top + size / 2], half = size / 2;
  ctx.fillStyle = themeColor("--surface");
  ctx.fillRect(left, top, size, size);
  const lines = { strokeStyle: themeColor("--grid"), lineWidth: 1 };
  strokePath(ctx, [[left, center[1]], [left + size, center[1]]], lines);
  strokePath(ctx, [[center[0], top], [center[0], top + size]], lines);
  ctx.strokeStyle = themeColor("--axis");
  ctx.strokeRect(left, top, size, size);
  return (right, up) => [center[0] + right * half, center[1] - up * half];
}

function drawDot(ctx, [x, y], radius, { fill, stroke }) {
  ctx.beginPath();
  ctx.arc(x, y, radius, 0, 2 * Math.PI);
  if (fill) Object.assign(ctx, { fillStyle: fill }).fill();
  if (stroke) Object.assign(ctx, { strokeStyle: stroke, lineWidth: 2 }).stroke();
}

/** Seen from above, nose up: the dots move the way the drone leans. */
class TiltDial {
  constructor(parent) {
    const panel = addElement(parent, "section", "", "instrument");
    addElement(panel, "h3", "Tilt");
    this.canvas = addElement(panel, "canvas");
    this.canvas.setAttribute("aria-label", "Tilt dial");
    this.actual = this.#addRow(panel, { name: "Actual", color: "--actual" });
    this.wanted = this.#addRow(panel, { name: "Wanted", color: "--ink-soft", dashed: true });
    this.limit = this.#addRow(panel, { name: "Axis limit", color: "--axis" });
  }

  #addRow(panel, series) {
    const row = addElement(panel, "div", "", "reading");
    const name = addElement(row, "span");
    addSeriesKey(name, series);
    name.append(series.name);
    return addElement(row, "span");
  }

  draw(sample, { maxTilt }) { // the limit is in degrees, for roll and pitch separately
    const { ctx, width, height } = prepareCanvas(this.canvas);
    const size = Math.min(width, height) - 2 * INSTRUMENT_PADDING;
    const place = drawFace(ctx, (width - size) / 2, INSTRUMENT_PADDING, size);
    const atLimit = Math.max(Math.abs(sample.want_phi), Math.abs(sample.want_theta)) >= maxTilt - 0.01;

    this.#drawLimit(ctx, place, atLimit);
    const wanted = place(...this.#onDial(sample.want_phi, sample.want_theta, maxTilt));
    const actual = place(...this.#onDial(sample.phi, sample.theta, maxTilt));
    strokePath(ctx, [place(0, 0), actual], { strokeStyle: themeColor("--actual"), lineWidth: 2 });
    drawDot(ctx, actual, 5, { fill: themeColor("--actual") });
    drawDot(ctx, wanted, 7, { stroke: themeColor("--ink-soft") });

    this.actual.textContent = `${sample.tilt.toFixed(1)}°`;
    this.wanted.textContent = `${sample.want_tilt.toFixed(1)}°`;
    this.limit.textContent = atLimit ? `${maxTilt.toFixed(0)}° reached` : `${maxTilt.toFixed(0)}°`;
  }

  /** Roll and pitch to dial units; past the range the dot stays on the edge. */
  #onDial(phi, theta, maxTilt) {
    const range = Math.max(maxTilt * DIAL_RANGE, Math.abs(phi), Math.abs(theta));
    return [phi / range, theta / range];
  }

  #drawLimit(ctx, place, reached) {
    const edge = 1 / DIAL_RANGE;
    const [left, top] = place(-edge, edge), [right, bottom] = place(edge, -edge);
    ctx.strokeStyle = themeColor(reached ? "--accent" : "--axis");
    ctx.lineWidth = reached ? 2 : 1;
    ctx.strokeRect(left, top, right - left, bottom - top);
  }
}

/** The transmitter as the pilot holds it, mode 2: throttle and yaw on the left. */
class StickDisplay {
  constructor(parent) {
    const panel = addElement(parent, "section", "", "instrument sticks");
    addElement(panel, "h3", "Pilot sticks");
    const row = addElement(panel, "div", "", "gimbals");
    this.gimbals = [
      this.#addGimbal(row, "Throttle / yaw", "stick_yaw", "stick_throttle"),
      this.#addGimbal(row, "Pitch / roll", "stick_roll", "stick_pitch"),
    ];
    const reading = addElement(panel, "div", "", "reading");
    addElement(reading, "span", "Arm switch");
    this.armSwitch = addElement(reading, "span");
  }

  #addGimbal(row, label, right, up) {
    const figure = addElement(row, "div");
    const canvas = addElement(figure, "canvas");
    canvas.setAttribute("aria-label", label);
    addElement(figure, "div", label, "caption");
    return { canvas, right, up };
  }

  draw(sample) {
    for (const { canvas, right, up } of this.gimbals) {
      const { ctx, width } = prepareCanvas(canvas);
      const place = drawFace(ctx, INSTRUMENT_PADDING, INSTRUMENT_PADDING, width - 2 * INSTRUMENT_PADDING);
      const stick = place(sample[right], sample[up]);
      strokePath(ctx, [place(0, 0), stick], { strokeStyle: themeColor("--ink-soft"), lineWidth: 3 });
      drawDot(ctx, stick, 6, { fill: themeColor("--ink") });
    }
    this.armSwitch.textContent = sample.arm_switch > 0.5 ? "On" : "Off";
  }
}
