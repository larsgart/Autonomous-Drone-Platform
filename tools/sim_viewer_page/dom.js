// Small helpers shared by the other scripts.

const clamp = (value, low, high) => Math.max(low, Math.min(high, value));

const byId = id => document.getElementById(id);

const themeColor = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

function addElement(parent, tag, text = "", className = "") {
  const element = document.createElement(tag);
  element.textContent = text;
  if (className) element.className = className;
  parent.append(element);
  return element;
}

/** Short line in a series' colour, to put beside its name. */
function addSeriesKey(parent, { color, dashed }) {
  const key = addElement(parent, "i", "", dashed ? "key dashed" : "key");
  key.style.borderTopColor = `var(${color})`;
}

/** Match the canvas to its CSS size and pixel ratio, and clear it. */
function prepareCanvas(canvas) {
  const ratio = devicePixelRatio || 1;
  const width = canvas.clientWidth, height = canvas.clientHeight;
  const pixelWidth = Math.round(width * ratio), pixelHeight = Math.round(height * ratio);
  if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
    canvas.width = pixelWidth;
    canvas.height = pixelHeight;
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.clearRect(0, 0, width, height);
  return { ctx, width, height };
}
