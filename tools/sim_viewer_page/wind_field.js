// The wind as streaks carried past the drone. The simulated wind is the same
// everywhere, so all streaks are parallel; they move at the true wind speed.

const WIND_STREAKS = 90;
const WIND_BOX = [6, 2.8, 6];        // m, the box around the drone that holds the streaks
const STREAK_SECONDS = 0.07;         // how much travel one streak spans
const FULL_WIND_OPACITY_SPEED = 2;   // m/s, weaker wind is drawn fainter
const EDGE_FADE = 0.3;               // share of the box over which streaks fade in and out

// Evenly scattered fixed starting points (the R3 low-discrepancy sequence).
const WIND_SEEDS = Array.from({ length: WIND_STREAKS }, (_, i) =>
  [0.8191725, 0.6710436, 0.5497005].map((step, axis) => ((i + 1) * step % 1) * WIND_BOX[axis]));

/**
 * Streaks to draw as {tail, head, opacity}. `travel` is how far the wind has
 * carried the air since the start, so scrubbing time moves the streaks exactly.
 */
function windStreaks(wind, travel, center) {
  const speed = Math.hypot(...wind);
  if (speed < 0.05) return [];
  const strength = Math.min(speed / FULL_WIND_OPACITY_SPEED, 1);
  return WIND_SEEDS.map(seed => {
    // Wrap round the box, which follows the drone while the streaks stay in the air.
    const fromCenter = seed.map((value, axis) => {
      const size = WIND_BOX[axis];
      const wrapped = (value + travel[axis] - center[axis]) % size;
      return (wrapped + size) % size - size / 2;
    });
    const edgeDistance = Math.min(...fromCenter.map((value, axis) => 1 - Math.abs(value) / (WIND_BOX[axis] / 2)));
    const head = add(center, fromCenter);
    return {
      head,
      tail: subtract(head, scale(wind, STREAK_SECONDS)),
      opacity: strength * Math.min(edgeDistance / EDGE_FADE, 1),
    };
  });
}
