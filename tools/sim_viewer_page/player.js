// Playback: owns the current recording and time, and redraws when they change.

const MOTOR_COLORS = ["--motor-1", "--motor-2", "--motor-3", "--motor-4"]; // logical motor order
const DISPLAY_FRAME_S = 1 / 60;
const MAX_FRAME_S = 0.1; // a background tab must not skip ahead

class Player {
  constructor({ recordings, motorNames, motorPositions, spinCcw, propDiameter }) {
    this.recordings = recordings.map(recording => new Recording(recording));
    this.time = 0;
    this.playing = false;
    this.lastFrame = 0;
    this.needsDraw = true;

    const onChange = () => this.redraw();
    const onSeek = time => this.scrubTo(time);
    this.view = new View3D(byId("view"), {
      motorPositions, spinCcw, propRadius: propDiameter / 2, motorColors: MOTOR_COLORS, onChange,
    });
    this.charts = new ChartPanel(byId("charts"), { motorNames, motorColors: MOTOR_COLORS, onChange, onSeek });
    this.instruments = [new TiltDial(byId("instruments")), new StickDisplay(byId("instruments"))];
    this.events = new EventTimeline(byId("events"), time => this.seek(time));
    this.arrowLegend = new ArrowLegend(byId("arrows"));
    new PanelToggle(byId("toggle-runs"), byId("runs"), { label: "Runs", arrows: ["‹", "›"], arrowFirst: true });
    new PanelToggle(byId("toggle-charts"), byId("charts"), { label: "Charts", arrows: ["›", "‹"] });
    this.#addScenarioButtons();
    this.#listen();
  }

  start() {
    this.select(this.recordings.find(({ id }) => `#${id}` === location.hash) ?? this.recordings[0]);
    requestAnimationFrame(now => this.#onFrame(now));
  }

  select(recording) {
    this.recording = recording;
    byId("title").textContent = recording.title;
    byId("description").textContent = recording.description;
    byId("time").max = recording.duration;
    for (const button of byId("scenarios").children) {
      button.setAttribute("aria-current", button.dataset.id === recording.id);
    }
    this.events.load(recording);
    this.charts.load(recording);
    this.arrowLegend.load(recording);
    history.replaceState(null, "", `#${recording.id}`);
    this.seek(0);
    this.setPlaying(true);
  }

  seek(time) {
    this.time = clamp(time, 0, this.recording.duration);
    this.redraw();
  }

  /** Seek by hand: playback stops where the user puts it. */
  scrubTo(time) {
    this.setPlaying(false);
    this.seek(time);
  }

  setPlaying(playing) {
    if (playing && this.time >= this.recording.duration) this.time = 0;
    this.playing = playing;
    byId("play").textContent = playing ? "Pause" : "Play";
    this.redraw();
  }

  redraw() {
    this.needsDraw = true;
  }

  #addScenarioButtons() {
    for (const recording of this.recordings) {
      const button = addElement(byId("scenarios"), "button", recording.title);
      button.dataset.id = recording.id;
      button.addEventListener("click", () => this.select(recording));
    }
  }

  #listen() {
    byId("play").addEventListener("click", () => this.setPlaying(!this.playing));
    byId("time").addEventListener("input", event => this.scrubTo(Number(event.target.value)));
    addEventListener("keydown", event => {
      // Space already presses a focused button or opens a focused menu.
      if (event.key !== " " || event.target.matches("button, select")) return;
      event.preventDefault();
      this.setPlaying(!this.playing);
    });
    // Covers window resizes and folding side panels.
    new ResizeObserver(() => this.redraw()).observe(byId("view"));
  }

  #onFrame(now) {
    if (this.playing) this.#advance(Math.min(MAX_FRAME_S, (now - this.lastFrame) / 1000));
    this.lastFrame = now;
    if (this.needsDraw) {
      this.needsDraw = false;
      this.#draw();
    }
    requestAnimationFrame(next => this.#onFrame(next));
  }

  get speed() {
    return Number(byId("speed").value);
  }

  #advance(seconds) {
    this.seek(this.time + seconds * this.speed);
    if (this.time >= this.recording.duration) this.setPlaying(false);
  }

  #draw() {
    const { recording, time } = this;
    const sample = recording.sampleAt(time);
    // Simulated time one display frame covers: how far the props smear.
    this.view.draw(recording, time, sample, this.playing ? this.speed * DISPLAY_FRAME_S : 0);
    this.charts.draw(time, sample);
    this.arrowLegend.draw(sample);
    for (const instrument of this.instruments) instrument.draw(sample, recording);
    this.events.draw(time);
    byId("time").value = time;
    byId("clock").textContent = `${time.toFixed(2)} / ${recording.duration.toFixed(1)} s`;
    byId("status").textContent = this.#statusText(sample.phase);
  }

  #statusText(phase) {
    const event = this.recording.lastEventAt(this.time);
    const isNews = event && event.label.toLowerCase() !== phase; // phase changes are events too
    return isNews ? `Mode: ${phase} · ${event.label}` : `Mode: ${phase}`;
  }
}

const player = new Player(JSON.parse(byId("data").textContent));
player.start();
