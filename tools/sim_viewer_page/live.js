// A flight still going on: the last seconds of it, growing as rows stream in
// from tools/live_view.py.

const LIVE_DELAY_S = 0.15;       // shown this far behind the newest row, to ride out network jitter
const LIVE_JUMP_S = 0.5;         // further off than this, jump instead of catching up
const LIVE_CATCH_UP = 0.05;      // share of the timing error removed each frame
const SIGNAL_LOST_MS = 1000;
const RECONNECT_MS = 2500;       // of silence

class LiveRecording extends Recording {
  constructor(description) {
    super({ ...description, rows: [], events: [] });
    this.names = description.columns;
    this.historySeconds = description.historySeconds;
    this.growing = true;
  }

  get start() {
    return this.times[0] ?? 0;
  }

  get timeLabels() {
    return [`−${(this.duration - this.start).toFixed(0)} s`, "latest"];
  }

  append(rows) {
    for (const row of rows) {
      this.names.forEach((name, i) => this.columns[name].push(row[i]));
      this.extendIntegrals();
    }
    const expired = this.indexAt(this.duration - this.historySeconds);
    if (expired <= 0) return;
    for (const values of [...Object.values(this.columns), ...Object.values(this.integrals)]) values.splice(0, expired);
  }
}

class LiveStream {
  /** `onStart(recording)` is called whenever a stream begins, also after a reconnect. */
  constructor(description, onStart) {
    this.description = description;
    this.onStart = onStart;
    this.lastRowsAt = -Infinity;
    this.#connect();
    // A dropped Wi-Fi link can leave a connection open but silent, so do not
    // wait for the browser to notice.
    setInterval(() => {
      if (performance.now() - this.lastMessageAt > RECONNECT_MS) this.#connect();
    }, RECONNECT_MS / 2);
  }

  #connect() {
    this.source?.close();
    this.lastMessageAt = performance.now();
    this.source = new EventSource("/stream");
    this.source.addEventListener("message", ({ data }) => this.#receive(JSON.parse(data)));
  }

  /** The first message of a connection has `reset` set and carries the history. */
  #receive({ reset, rows, events }) {
    this.lastMessageAt = performance.now();
    if (reset) this.recording = new LiveRecording(this.description);
    this.recording.events.push(...events);
    this.recording.append(rows);
    if (rows.length) this.lastRowsAt = performance.now();
    if (reset) this.onStart(this.recording);
  }

  /** The time to show `seconds` after `time`: steadily on, just behind the newest row. */
  advance(time, seconds) {
    const { start, duration } = this.recording;
    const target = duration - LIVE_DELAY_S;
    const next = time + seconds;
    const error = target - next;
    return clamp(Math.abs(error) > LIVE_JUMP_S ? target : next + LIVE_CATCH_UP * error, start, duration);
  }

  /** What is wrong with the data on screen, or "" if nothing is. */
  problem(sample) {
    if (!sample) return "Waiting for the flight controller";
    const silence = performance.now() - this.lastRowsAt;
    if (silence > SIGNAL_LOST_MS) return `Signal lost ${(silence / 1000).toFixed(0)} s ago, this is old data`;
    const { poseTimeout, rcTimeout } = this.description;
    const lost = [];
    if (sample.pose_age > poseTimeout) lost.push("no camera tracking");
    if (sample.rc_age > rcTimeout) lost.push("no RC signal");
    return lost.join(", ").replace(/^./, first => first.toUpperCase());
  }
}
