// Minimal WebGL renderer: draws meshes with depth and simple lighting on its
// own canvas, which the 3D view then copies into the scene.

const VERTEX_SHADER = `
  attribute vec3 position;
  attribute vec3 normal;
  attribute float alpha;
  uniform mat3 bodyToView;
  uniform float cameraDistance;
  uniform vec2 zoom;
  varying vec3 viewPosition;
  varying vec3 viewNormal;
  varying float opacity;
  const float NEAR = 0.05, FAR = 60.0;
  void main() {
    vec3 p = bodyToView * position;
    float depth = cameraDistance - p.z;
    viewPosition = vec3(p.xy, -depth);
    viewNormal = bodyToView * normal;
    opacity = alpha;
    gl_Position = vec4(p.xy * zoom, (depth * (FAR + NEAR) - 2.0 * FAR * NEAR) / (FAR - NEAR), depth);
  }`;

const FRAGMENT_SHADER = `
  precision mediump float;
  uniform vec3 color;
  uniform vec3 light;
  varying vec3 viewPosition;
  varying vec3 viewNormal;
  varying float opacity;
  void main() {
    vec3 n = normalize(viewNormal);
    if (dot(n, viewPosition) > 0.0) n = -n; // light whichever side faces the camera
    float brightness = 0.55 + 0.5 * max(dot(n, light), 0.0);
    gl_FragColor = vec4(min(color * brightness, 1.0) * opacity, opacity);
  }`;

class MeshRenderer {
  constructor() {
    this.canvas = document.createElement("canvas");
    this.gl = this.canvas.getContext("webgl", { antialias: true });
    if (!this.gl) return;
    const { gl } = this;
    this.program = this.#link();
    gl.useProgram(this.program);
    gl.enable(gl.DEPTH_TEST);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA); // colours are premultiplied
    this.streamBuffer = gl.createBuffer();
  }

  get available() {
    return Boolean(this.gl);
  }

  #link() {
    const { gl } = this;
    const program = gl.createProgram();
    for (const [type, source] of [[gl.VERTEX_SHADER, VERTEX_SHADER], [gl.FRAGMENT_SHADER, FRAGMENT_SHADER]]) {
      const shader = gl.createShader(type);
      gl.shaderSource(shader, source);
      gl.compileShader(shader);
      gl.attachShader(program, shader);
      if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(shader));
    }
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(program));
    return program;
  }

  /** Copy a mesh that never changes to the GPU once. */
  upload(mesh) {
    const { gl } = this;
    const buffer = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(mesh.vertices), gl.STATIC_DRAW);
    return { buffer, count: mesh.vertices.length / VERTEX_FLOATS };
  }

  /** Start a frame. `bodyToView` holds the body axes as view vectors (right, up, toward the camera). */
  begin({ width, height, focal, cameraDistance, bodyToView, light }) {
    const { gl, canvas } = this;
    const ratio = devicePixelRatio || 1;
    const pixelWidth = Math.round(width * ratio), pixelHeight = Math.round(height * ratio);
    if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
      canvas.width = pixelWidth;
      canvas.height = pixelHeight;
    }
    gl.viewport(0, 0, pixelWidth, pixelHeight);
    gl.depthMask(true);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.uniformMatrix3fv(this.#uniform("bodyToView"), false, bodyToView.flat());
    gl.uniform1f(this.#uniform("cameraDistance"), cameraDistance);
    gl.uniform2f(this.#uniform("zoom"), 2 * focal / width, 2 * focal / height);
    gl.uniform3fv(this.#uniform("light"), normalize(light));
  }

  drawSolid({ buffer, count }, color) {
    this.#draw(buffer, count, color);
  }

  /** Draw a see-through mesh that changes every frame. Call after the solids. */
  drawTransparent(mesh, color) {
    const { gl } = this;
    gl.depthMask(false);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.streamBuffer);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(mesh.vertices), gl.STREAM_DRAW);
    this.#draw(this.streamBuffer, mesh.vertices.length / VERTEX_FLOATS, color);
  }

  #draw(buffer, count, color) {
    const { gl, program } = this;
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    let offset = 0;
    for (const [name, size] of [["position", 3], ["normal", 3], ["alpha", 1]]) {
      const location = gl.getAttribLocation(program, name);
      gl.enableVertexAttribArray(location);
      gl.vertexAttribPointer(location, size, gl.FLOAT, false, VERTEX_FLOATS * 4, offset * 4);
      offset += size;
    }
    gl.uniform3fv(this.#uniform("color"), rgbFromHex(color));
    gl.drawArrays(gl.TRIANGLES, 0, count);
  }

  #uniform(name) {
    return this.gl.getUniformLocation(this.program, name);
  }
}

const rgbFromHex = hex => [1, 3, 5].map(i => parseInt(hex.slice(i, i + 2), 16) / 255);
