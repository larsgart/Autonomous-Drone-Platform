// The 3D scene: ground, trail, drone and arrows. World axes are those of
// models/config.py: X right, Y up, Z backward. The camera orbits the drone.

const NEAR_PLANE = 0.05;
const GRID_RADIUS = 14;          // m, the ground grid fades out toward this
const GRID_FADE_STEPS = 8;
const GROUND_Y = FOOT_Y;         // the simulator rests at height 0, on its feet
const LIGHT_DIRECTION = [0.4, 1, 0.5];
const SHADOW_RADIUS = 0.13;      // m
const MOTOR_ARROW_PER_PERCENT = 0.002;  // m
const ARROW_LENGTH_PER_SPEED = 0.25;  // m per m/s
const MAX_ARROW_LENGTH = 0.8;    // m, so a wild estimate stays in view
const MIN_ARROW_LENGTH = 0.0125; // m, shorter ones are not drawn (0.05 m/s)
// Drawn in this order, so equal velocities stay visible on top of each other.
const ARROWS = [["est", 6], ["v", 3], ["sp", 2]]
  .map(([prefix, width]) => ({ width, ...VELOCITIES.find(velocity => velocity.prefix === prefix) }));

/** Closed 32-sided circle in the plane of X and Z. */
function circle([x, y, z], radius) {
  return Array.from({ length: 33 }, (_, i) => {
    const angle = i * Math.PI / 16;
    return [x + radius * Math.cos(angle), y, z + radius * Math.sin(angle)];
  });
}

class View3D {
  constructor(canvas, { motorPositions, spinCcw, propRadius, motorColors, onChange }) {
    this.canvas = canvas;
    Object.assign(this, { motorPositions, spinCcw, propRadius, motorColors });
    this.renderer = new MeshRenderer();
    if (this.renderer.available) {
      const meshes = Object.entries(buildFrame(motorPositions));
      this.frame = Object.fromEntries(meshes.map(([material, mesh]) => [material, this.renderer.upload(mesh)]));
    }
    this.camera = { yaw: 0.6, pitch: 0.35, distance: 1.8 };
    this.#listen(onChange);
  }

  #listen(onChange) {
    const { canvas, camera } = this;
    canvas.addEventListener("pointerdown", event => canvas.setPointerCapture(event.pointerId));
    canvas.addEventListener("pointermove", event => {
      if (!event.buttons) return;
      camera.yaw -= event.movementX * 0.008;
      camera.pitch = clamp(camera.pitch + event.movementY * 0.008, -0.1, 1.5);
      onChange();
    });
    canvas.addEventListener("wheel", event => {
      event.preventDefault();
      camera.distance = clamp(camera.distance * Math.exp(event.deltaY * 0.001), 0.4, 15);
      onChange();
    }, { passive: false });
  }

  /** `exposure` is the simulated time the frame spans, which blurs the props. */
  draw(recording, time, sample, exposure) {
    Object.assign(this, prepareCanvas(this.canvas));
    this.focal = Math.min(this.width, this.height) * 1.1;
    this.target = [sample.x, sample.y, sample.z];
    this.#drawGround();
    this.#drawTrail(recording, time);
    const wind = windStreaks(windVelocity(sample), recording.windTravelAt(time), this.target);
    const isBehindDrone = ({ head }) => this.#toCamera(head)[2] > this.camera.distance;
    this.#drawWindStreaks(wind.filter(isBehindDrone));
    this.#drawDrone(recording, time, sample, exposure);
    this.#drawMotorArrows(sample);
    this.#drawVelocityArrows(recording, sample);
    this.#drawWindStreaks(wind.filter(streak => !isBehindDrone(streak)));
    if (!this.renderer.available) this.#drawWebGLNotice();
  }

  // ---- projection ----

  /** World direction -> view axes: right, up, toward the camera. */
  #toViewAxes([x, y, z]) {
    const { yaw, pitch } = this.camera;
    const back = Math.sin(yaw) * x + Math.cos(yaw) * z;
    return [
      Math.cos(yaw) * x - Math.sin(yaw) * z,
      Math.cos(pitch) * y - Math.sin(pitch) * back,
      Math.sin(pitch) * y + Math.cos(pitch) * back,
    ];
  }

  /** World point -> right, up and depth in front of the camera. */
  #toCamera(point) {
    const [right, up, toward] = this.#toViewAxes(subtract(point, this.target));
    return [right, up, this.camera.distance - toward];
  }

  #toScreen([x, y, depth]) {
    return [this.width / 2 + this.focal * x / depth, this.height / 2 - this.focal * y / depth];
  }

  #line(points, color, width, dash = []) {
    this.#segments(points.slice(1).map((point, i) => [points[i], point]), color, width, dash);
  }

  #segments(segments, color, width, dash = []) {
    const { ctx } = this;
    ctx.beginPath();
    for (const [from, to] of segments) {
      const visible = clipToNearPlane(this.#toCamera(from), this.#toCamera(to));
      if (!visible) continue;
      ctx.moveTo(...this.#toScreen(visible[0]));
      ctx.lineTo(...this.#toScreen(visible[1]));
    }
    Object.assign(ctx, { strokeStyle: color, lineWidth: width, lineJoin: "round", lineCap: "round" });
    ctx.setLineDash(dash);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  #polygon(points, color) {
    const { ctx } = this;
    const inCamera = points.map(point => this.#toCamera(point));
    if (inCamera.some(point => point[2] < NEAR_PLANE)) return;
    ctx.beginPath();
    for (const point of inCamera) ctx.lineTo(...this.#toScreen(point));
    ctx.closePath();
    ctx.fillStyle = color;
    ctx.fill();
  }

  // ---- scene ----

  #drawGround() {
    const [x, , z] = this.target;
    const color = themeColor("--axis");
    this.#gridByFade().forEach((segments, step) => {
      this.ctx.globalAlpha = 0.75 * ((step + 1) / GRID_FADE_STEPS) ** 1.5;
      this.#segments(segments, color, 1);
    });
    this.ctx.globalAlpha = 1;
    this.#polygon(circle([x, GROUND_Y, z], SHADOW_RADIUS), themeColor("--grid"));
    this.#line([this.target, [x, GROUND_Y, z]], color, 1);
  }

  /** Grid segments of 1 m around the drone, grouped from faintest to brightest. */
  #gridByFade() {
    const [x, , z] = this.target;
    const centerX = Math.round(x), centerZ = Math.round(z);
    const groups = Array.from({ length: GRID_FADE_STEPS }, () => []);
    const addSegment = (from, to) => {
      const distance = Math.hypot((from[0] + to[0]) / 2 - x, (from[2] + to[2]) / 2 - z);
      const step = Math.floor((1 - distance / GRID_RADIUS) * GRID_FADE_STEPS);
      groups[Math.min(step, GRID_FADE_STEPS - 1)]?.push([from, to]);
    };
    for (let i = -GRID_RADIUS; i <= GRID_RADIUS; i++) {
      for (let j = -GRID_RADIUS; j < GRID_RADIUS; j++) {
        addSegment([centerX + i, GROUND_Y, centerZ + j], [centerX + i, GROUND_Y, centerZ + j + 1]);
        addSegment([centerX + j, GROUND_Y, centerZ + i], [centerX + j + 1, GROUND_Y, centerZ + i]);
      }
    }
    return groups;
  }

  #drawTrail(recording, time) {
    const { columns } = recording;
    const last = recording.indexAt(time);
    const trail = [];
    for (let i = 0; i <= last; i++) trail.push([columns.x[i], columns.y[i], columns.z[i]]);
    this.#line([...trail, this.target], themeColor("--ink-soft"), 1.5);
  }

  #drawDrone(recording, time, sample, exposure) {
    const { renderer } = this;
    if (!renderer.available) return;
    const { width, height, focal } = this;
    renderer.begin({
      width, height, focal,
      cameraDistance: this.camera.distance,
      bodyToView: [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map(axis => this.#toViewAxes(rotateToWorld(sample, axis))),
      light: this.#toViewAxes(LIGHT_DIRECTION),
    });
    for (const [material, mesh] of Object.entries(this.frame)) {
      renderer.drawSolid(mesh, themeColor(`--drone-${material}`));
    }
    this.motorPositions.forEach((position, i) => {
      const angle = 2 * Math.PI * this.spinCcw[i] * recording.turnsAt(i, time);
      const sweep = 2 * Math.PI * this.spinCcw[i] * sample[`rpm${i}`] / 60 * exposure;
      renderer.drawTransparent(buildProp(position, this.propRadius, angle, sweep), themeColor(this.motorColors[i]));
    });
    this.ctx.drawImage(renderer.canvas, 0, 0, width, height);
  }

  /** Push of each motor along the drone's up axis, scaled by its output. */
  #drawMotorArrows(sample) {
    this.motorPositions.forEach(([x, z], i) => {
      const start = add(rotateToWorld(sample, [x, PROP_Y + 0.004, z]), this.target);
      const push = rotateToWorld(sample, [0, sample[`m${i}`] * MOTOR_ARROW_PER_PERCENT, 0]);
      this.#arrow(start, push, themeColor(this.motorColors[i]), 3);
    });
  }

  #drawVelocityArrows(recording, sample) {
    for (const { prefix, color, width, dashed } of ARROWS) {
      if (!recording.hasVelocity(prefix)) continue;
      const offset = velocityToOffset(worldVelocity(sample, prefix));
      this.#arrow(this.target, offset, themeColor(color), width, dashed ? [6, 5] : []);
    }
  }

  #drawWindStreaks(streaks) {
    const color = themeColor("--ink");
    for (const { tail, head, opacity } of streaks) {
      const middle = scale(add(tail, head), 0.5);
      // The tail fades out like a comet's.
      this.ctx.globalAlpha = 0.3 * opacity;
      this.#line([tail, middle], color, 1);
      this.ctx.globalAlpha = 0.8 * opacity;
      this.#arrow(middle, subtract(head, middle), color, 1);
    }
    this.ctx.globalAlpha = 1;
  }

  #arrow(start, offset, color, width, dash = []) {
    if (Math.hypot(...offset) < MIN_ARROW_LENGTH) return;
    const tip = add(start, offset);
    const ends = [start, tip].map(point => this.#toCamera(point));
    if (ends.some(point => point[2] < NEAR_PLANE)) return;
    this.#line([start, tip], color, width, dash);
    this.#arrowhead(...ends.map(point => this.#toScreen(point)), color, 6 + 2 * width);
  }

  /** Filled triangle at the tip, in screen space so it faces the viewer. */
  #arrowhead([startX, startY], [tipX, tipY], color, size) {
    const angle = Math.atan2(tipY - startY, tipX - startX);
    const barb = turn => [tipX - size * Math.cos(angle + turn), tipY - size * Math.sin(angle + turn)];
    const { ctx } = this;
    ctx.beginPath();
    ctx.moveTo(tipX + size * 0.4 * Math.cos(angle), tipY + size * 0.4 * Math.sin(angle));
    ctx.lineTo(...barb(0.5));
    ctx.lineTo(...barb(-0.5));
    ctx.closePath();
    ctx.fillStyle = color;
    ctx.fill();
  }

  #drawWebGLNotice() {
    Object.assign(this.ctx, { fillStyle: themeColor("--ink-soft"), font: "12px system-ui", textAlign: "left" });
    this.ctx.fillText("This browser has no WebGL, so the drone itself is not drawn.", 18, this.height - 10);
  }
}

/** Arrow for a velocity: length proportional to the speed, up to a cap. */
function velocityToOffset(velocity) {
  const length = Math.min(Math.hypot(...velocity) * ARROW_LENGTH_PER_SPEED, MAX_ARROW_LENGTH);
  return scale(normalize(velocity), length);
}

/** The part of a camera-space segment in front of the near plane, or null. */
function clipToNearPlane(a, b) {
  const aBehind = a[2] < NEAR_PLANE, bBehind = b[2] < NEAR_PLANE;
  if (aBehind && bBehind) return null;
  if (!aBehind && !bBehind) return [a, b];
  const fraction = (NEAR_PLANE - a[2]) / (b[2] - a[2]);
  const crossing = a.map((value, i) => value + fraction * (b[i] - value));
  return aBehind ? [crossing, b] : [a, crossing];
}
