// The drone's shape in body axes (X right, Y up, Z backward, metres; the arms
// lie at Y = 0). Proportions were measured from the CAD render
// Drone_Frame/Frame_Render.PNG (branch main), taking the motor positions of
// models/config.py as the scale and the camera bracket end as the nose.

const DECK_OUTLINE = [ // [x, z], a rectangle with cut corners
  [0.022, -0.076], [0.046, -0.052], [0.046, 0.052], [0.022, 0.076],
  [-0.022, 0.076], [-0.046, 0.052], [-0.046, -0.052], [-0.022, -0.076],
];
const DECK_THICKNESS = 0.004;
const LOWER_DECK_Y = 0.007;
const UPPER_DECK_Y = 0.032;
const ARM_HEIGHT = 0.012;
const CUP_RADIUS = 0.019;
const CUP_HEIGHT = 0.021;
const CUP_OPENING = 0.55;        // rad either side of the arm
const FOOT_Y = -0.048;
const PROP_Y = 0.026;
const BLADE_OUTLINE = [ // [distance from hub / prop radius, half width in m]
  [0.06, 0.004], [0.25, 0.009], [0.6, 0.008], [0.9, 0.006], [1, 0.002],
];
const BLUR_ALPHA = 0.35;
const BLUR_SLICES = 24;

const CORNERS = [[1, -1], [1, 1], [-1, 1], [-1, -1]]; // signs of x and z

/** The fixed parts, one mesh per material. */
function buildFrame(motorPositions) {
  const frame = new Mesh(), accent = new Mesh(), metal = new Mesh();
  addDecks(frame);
  addBatteryCage(frame);
  for (const corner of CORNERS) addLeg(frame, corner);
  addCameraBracket(accent);
  for (const position of motorPositions) {
    addArm(accent, position);
    addMotorCup(accent, position);
    metal.cylinder([position[0], -0.004, position[1]], 0.0135, 0.022);
    metal.cylinder([position[0], 0.018, position[1]], 0.0025, PROP_Y - 0.016);
  }
  return { frame, accent, metal };
}

function addDecks(mesh) {
  mesh.plate(DECK_OUTLINE, LOWER_DECK_Y, LOWER_DECK_Y + DECK_THICKNESS);
  // The upper deck is an open frame.
  const y = UPPER_DECK_Y + DECK_THICKNESS / 2;
  const inset = DECK_OUTLINE.map(([x, z]) => [x * 0.94, y, z * 0.96]);
  inset.forEach((corner, i) => mesh.bar(corner, inset[(i + 1) % inset.length], DECK_THICKNESS, 0.007));
  for (const z of [-0.05, 0.046]) mesh.bar([-0.043, y, z], [0.043, y, z], DECK_THICKNESS, 0.007);
  for (const x of [-0.016, 0.016]) mesh.bar([x, y, 0.046], [x, y, 0.073], DECK_THICKNESS, 0.006);
  for (const [sx, sz] of CORNERS) {
    mesh.cylinder([sx * 0.04, LOWER_DECK_Y, sz * 0.052], 0.0042, UPPER_DECK_Y - LOWER_DECK_Y, 12);
  }
}

function addBatteryCage(mesh) {
  const x = 0.02, top = 0.004, bottom = -0.024;
  for (const z of [-0.03, 0.03]) {
    mesh.bar([-x, bottom, z], [x, bottom, z], 0.003, 0.004);
    for (const side of [-x, x]) mesh.bar([side, bottom, z], [side, top, z], 0.004, 0.003);
  }
  for (const side of [-x, x]) mesh.bar([side, bottom, -0.03], [side, bottom, 0.03], 0.003, 0.004);
}

/** Leg that curves outward from under the arm's root. */
function addLeg(mesh, [sx, sz]) {
  const spine = [[0.034, 0.002, 0.058], [0.043, -0.012, 0.066], [0.049, -0.029, 0.071], [0.055, FOOT_Y, 0.076]];
  const width = [0.02, 0.013, 0.01, 0.009];
  const points = spine.map(([x, y, z]) => [sx * x, y, sz * z]);
  for (let i = 1; i < points.length; i++) mesh.bar(points[i - 1], points[i], 0.01, width[i - 1], width[i]);
}

/** Upright square bracket at the nose, and the clip on the deck below it. */
function addCameraBracket(mesh) {
  const z = -0.062, bottom = UPPER_DECK_Y + DECK_THICKNESS, top = bottom + 0.028, half = 0.014;
  mesh.bar([-0.019, bottom + 0.002, z], [0.019, bottom + 0.002, z], 0.004, 0.009);
  mesh.bar([-half, top, z], [half, top, z], 0.003, 0.004);
  for (const x of [-half, half]) mesh.bar([x, bottom, z], [x, top, z], 0.004, 0.003);
  const clipY = LOWER_DECK_Y + DECK_THICKNESS + 0.002;
  mesh.bar([-0.014, clipY + 0.003, -0.056], [0.014, clipY + 0.003, -0.056], 0.008, 0.002);
  for (const x of [-0.012, 0, 0.012]) mesh.bar([x, clipY, -0.056], [x, clipY, -0.078], 0.003, 0.002);
}

/** Tapered arm with a long slot: two rails that meet at both ends. */
function addArm(mesh, [motorX, motorZ]) {
  const distance = Math.hypot(motorX, motorZ);
  const out = [motorX / distance, 0, motorZ / distance];
  const side = [-out[2], 0, out[0]];
  const point = (along, across) => add(scale(out, along), scale(side, across));
  const root = 0.056, tip = distance - CUP_RADIUS + 0.002;
  for (const s of [-1, 1]) mesh.bar(point(root, s * 0.0155), point(tip, s * 0.0072), ARM_HEIGHT, 0.0075, 0.005);
  mesh.bar(point(root - 0.004, 0), point(root + 0.013, 0), ARM_HEIGHT, 0.038, 0.034);
  mesh.bar(point(tip - 0.007, 0), point(tip, 0), ARM_HEIGHT, 0.02);
}

/** Open cup round the motor; the gap faces the arm. */
function addMotorCup(mesh, [x, z]) {
  const inward = Math.atan2(-z, -x), floor = -ARM_HEIGHT / 2;
  mesh.cylinder([x, floor, z], CUP_RADIUS, 0.002, 28);
  mesh.arcWall([x, floor, z], CUP_RADIUS, 0.0015, CUP_HEIGHT,
    inward + CUP_OPENING, inward + 2 * Math.PI - CUP_OPENING);
}

/**
 * A two-blade prop as a camera would catch it: sharp blades at rest, smeared
 * over the angle they `sweep` while the shutter is open, a disc once each blade
 * covers half a turn. Angles are counter-clockwise from above; `sweep` is
 * signed.
 */
function buildProp([x, z], radius, angle, sweep) {
  const mesh = new Mesh();
  const at = (r, a, across = 0) => [
    x + r * Math.cos(a) - across * Math.sin(a), PROP_Y, z - r * Math.sin(a) - across * Math.cos(a),
  ];
  const blur = Math.min(Math.abs(sweep) / Math.PI, 1);
  for (const blade of [angle, angle + Math.PI]) {
    if (blur < 1) addBlade(mesh, r => half => at(r * radius, blade, half), 1 - blur);
    const slice = -Math.sign(sweep) * blur * Math.PI / BLUR_SLICES;
    for (let i = 0; i < BLUR_SLICES && blur > 0; i++) {
      const fade = 1 - (1 - blur) * i / BLUR_SLICES; // fainter where the blade was earlier
      const a = blade + i * slice;
      mesh.triangle(at(0, a), at(radius, a), at(radius, a + slice), BLUR_ALPHA * fade);
    }
  }
  return mesh;
}

function addBlade(mesh, pointAt, alpha) {
  for (let i = 1; i < BLADE_OUTLINE.length; i++) {
    const [r0, w0] = BLADE_OUTLINE[i - 1], [r1, w1] = BLADE_OUTLINE[i];
    mesh.polygon([pointAt(r0)(-w0), pointAt(r1)(-w1), pointAt(r1)(w1), pointAt(r0)(w0)], alpha);
  }
}
