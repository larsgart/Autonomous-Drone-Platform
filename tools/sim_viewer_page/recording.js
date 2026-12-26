// One recorded flight: simulated (tools/sim_viewer.py) or from a log
// (tools/flight_data.py), which has no true velocity and no wind.

const QUATERNION = ["qx", "qy", "qz", "qw"];

// The three velocities each recording carries, as heading-frame columns
// <prefix>_fwd, <prefix>_right and <prefix>_up.
const VELOCITIES = [
  { prefix: "v", name: "Actual", color: "--actual" },
  { prefix: "est", name: "Estimated", color: "--estimated" },
  { prefix: "sp", name: "Stick command", color: "--ink-soft", dashed: true },
];

/** Rotate a body vector into the world by the sample's quaternion. */
function rotateToWorld({ qx, qy, qz, qw }, [x, y, z]) {
  const tx = 2 * (qy * z - qz * y);
  const ty = 2 * (qz * x - qx * z);
  const tz = 2 * (qx * y - qy * x);
  return [
    x + qw * tx + qy * tz - qz * ty,
    y + qw * ty + qz * tx - qx * tz,
    z + qw * tz + qx * ty - qy * tx,
  ];
}

/** One of VELOCITIES as a world vector: undo the heading rotation. */
function worldVelocity(sample, prefix) {
  const [noseX, , noseZ] = rotateToWorld(sample, [0, 0, -1]);
  const heading = Math.atan2(-noseX, -noseZ);
  const sin = Math.sin(heading), cos = Math.cos(heading);
  const forward = sample[`${prefix}_fwd`], right = sample[`${prefix}_right`];
  return [right * cos - forward * sin, sample[`${prefix}_up`], -right * sin - forward * cos];
}

const WIND_COLUMNS = ["wind_x", "wind_y", "wind_z"];
const windVelocity = sample => WIND_COLUMNS.map(name => sample[name] ?? 0);

class Recording {
  constructor({ id, title, description, maxTilt, columns, rows, events }) {
    Object.assign(this, { id, title, description, maxTilt, events });
    this.columns = Object.fromEntries(columns.map((name, i) => [name, rows.map(row => row[i])]));
    this.times = this.columns.t;
    const integrated = ["rpm0", "rpm1", "rpm2", "rpm3", ...WIND_COLUMNS].filter(name => this.has(name));
    this.integrals = Object.fromEntries(integrated.map(name => [name, []]));
    this.extendIntegrals();
  }

  has(column) {
    return column in this.columns;
  }

  hasVelocity(prefix) {
    return this.has(`${prefix}_fwd`);
  }

  get start() {
    return 0;
  }

  get duration() {
    return this.times[this.times.length - 1] ?? 0;
  }

  /** What to write at both ends of a time axis. */
  get timeLabels() {
    return ["0 s", `${this.duration.toFixed(1)} s`];
  }

  /** Integrals over time of some columns, brought up to the last sample. */
  extendIntegrals() {
    const { times } = this;
    for (const [name, totals] of Object.entries(this.integrals)) {
      const values = this.columns[name];
      for (let i = totals.length; i < values.length; i++) {
        totals.push(i === 0 ? 0 : totals[i - 1] + (values[i - 1] + values[i]) / 2 * (times[i] - times[i - 1]));
      }
    }
  }

  #integralAt(name, time) {
    const i = this.indexAt(time);
    const average = (this.columns[name][i] + this.sampleValue(name, time)) / 2;
    return this.integrals[name][i] + average * (time - this.times[i]);
  }

  /** Revolutions prop `motor` has made by `time`. */
  turnsAt(motor, time) {
    return this.#integralAt(`rpm${motor}`, time) / 60;
  }

  /** How far the wind has carried the air by `time`, m. */
  windTravelAt(time) {
    return this.has("wind_x") ? WIND_COLUMNS.map(name => this.#integralAt(name, time)) : [0, 0, 0];
  }

  /** One numeric column at `time`, interpolated between samples. */
  sampleValue(name, time) {
    const { i, j, fraction } = this.#bracket(time);
    return this.columns[name][i] + fraction * (this.columns[name][j] - this.columns[name][i]);
  }

  #bracket(time) {
    const i = this.indexAt(time);
    const j = Math.min(i + 1, this.times.length - 1);
    return { i, j, fraction: j > i ? (time - this.times[i]) / (this.times[j] - this.times[i]) : 0 };
  }

  /** Index of the last sample at or before `time`. */
  indexAt(time) {
    let low = 0, high = this.times.length - 1;
    while (low < high) {
      const middle = (low + high + 1) >> 1;
      if (this.times[middle] <= time) low = middle;
      else high = middle - 1;
    }
    return low;
  }

  /** Every column at `time`, interpolated between samples. */
  sampleAt(time) {
    const { i, j, fraction } = this.#bracket(time);
    const sample = {};
    for (const [name, values] of Object.entries(this.columns)) {
      sample[name] = name === "phase" ? values[i] : this.sampleValue(name, time);
    }
    return Object.assign(sample, this.#attitudeBetween(i, j, fraction));
  }

  /** Normalised blend of two quaternions, the short way round. */
  #attitudeBetween(i, j, fraction) {
    const from = QUATERNION.map(name => this.columns[name][i]);
    const to = QUATERNION.map(name => this.columns[name][j]);
    const sign = from.reduce((dot, value, k) => dot + value * to[k], 0) < 0 ? -1 : 1;
    const blend = from.map((value, k) => (1 - fraction) * value + fraction * sign * to[k]);
    const length = Math.hypot(...blend);
    return Object.fromEntries(QUATERNION.map((name, k) => [name, blend[k] / length]));
  }

  hasWind() {
    return WIND_COLUMNS.some(name => this.columns[name]?.some(value => value !== 0));
  }

  lastEventAt(time) {
    return this.events.findLast(event => event.t <= time + 1e-6);
  }
}
