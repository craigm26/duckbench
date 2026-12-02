// A caption panel for the headset: large white text on a near-black panel,
// drawn into the immersive session with plain WebGL.
//
// There is no DOM in an immersive session on a headset (dom-overlay is a
// handheld-AR feature), so anything the flat page says in text has to be drawn
// here or it is not said at all. The text is painted onto a 2D canvas and
// uploaded as a texture only when it changes.
const VERT = `
attribute vec2 aXY;
uniform mat4 uModel, uView, uProj;
varying vec2 vUV;
void main() {
  vUV = vec2(aXY.x + 0.5, 0.5 - aXY.y);
  gl_Position = uProj * uView * uModel * vec4(aXY, 0.0, 1.0);
}`;
const FRAG = `
precision mediump float;
uniform sampler2D uTex;
varying vec2 vUV;
void main() { gl_FragColor = texture2D(uTex, vUV); }`;

const W_PX = 1024, H_PX = 640;
export const PANEL_W = 0.8;                       // metres
export const PANEL_H = PANEL_W * H_PX / W_PX;     // 0.5 m

export function makeCaption(gl, wrap) {
  const compile = (type, src) => {
    const s = gl.createShader(type);
    gl.shaderSource(s, src); gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
    return s;
  };
  const prog = gl.createProgram();
  gl.attachShader(prog, compile(gl.VERTEX_SHADER, VERT));
  gl.attachShader(prog, compile(gl.FRAGMENT_SHADER, FRAG));
  gl.linkProgram(prog);
  const aXY = gl.getAttribLocation(prog, 'aXY');
  const uModel = gl.getUniformLocation(prog, 'uModel');
  const uView = gl.getUniformLocation(prog, 'uView');
  const uProj = gl.getUniformLocation(prog, 'uProj');
  const uTex = gl.getUniformLocation(prog, 'uTex');

  const buf = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, buf);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([
    -0.5, -0.5, 0.5, -0.5, 0.5, 0.5, -0.5, -0.5, 0.5, 0.5, -0.5, 0.5,
  ]), gl.STATIC_DRAW);

  const tex = gl.createTexture();
  const canvas = document.createElement('canvas');
  canvas.width = W_PX; canvas.height = H_PX;
  const ctx = canvas.getContext('2d');
  let shown = null;

  function paint(lines) {
    const key = lines.join('\n');
    if (key === shown) return;
    shown = key;
    ctx.clearRect(0, 0, W_PX, H_PX);
    ctx.fillStyle = 'rgba(0,0,0,0.88)';
    ctx.beginPath();
    ctx.roundRect ? ctx.roundRect(0, 0, W_PX, H_PX, 36) : ctx.rect(0, 0, W_PX, H_PX);
    ctx.fill();
    // The first line is what the duck is doing, so it is the biggest and the
    // brightest. Everything is white or yellow on black: the highest contrast
    // there is, which matters in passthrough where the room behind is bright.
    // Shrink to fit rather than cut a line off: the mode line and the hint
    // must always show, however long the status message above them is. The
    // status line gets at most three rows, ending in "..." if it had more.
    let rows = [], k = 1;
    for (k of [1, 0.86, 0.74, 0.64]) {
      rows = [];
      lines.forEach((l, i) => {
        const big = i === 0;
        let w = wrap(l, Math.floor((big ? 26 : 34) / k));
        if (big && w.length > 3) w = [...w.slice(0, 2), w[2] + ' ...'];
        for (const t of w) rows.push({ text: t, big, hint: i === lines.length - 1 && lines.length === 3 });
      });
      const h = 34 + rows.reduce((s, r) => s + (r.big ? 80 : 64) * k, 0);
      if (h <= H_PX - 16) break;
    }
    let y = 34;
    ctx.textBaseline = 'top';
    for (const r of rows) {
      if (y > H_PX - 40) break;
      ctx.font = `${r.big ? 700 : 600} ${Math.round((r.big ? 66 : 52) * k)}px system-ui, sans-serif`;
      ctx.fillStyle = r.hint ? '#ffd84d' : '#ffffff';
      ctx.fillText(r.text, 40, y);
      y += (r.big ? 80 : 64) * k;
    }
    gl.bindTexture(gl.TEXTURE_2D, tex);
    gl.pixelStorei(gl.UNPACK_PREMULTIPLY_ALPHA_WEBGL, true);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, canvas);
    gl.pixelStorei(gl.UNPACK_PREMULTIPLY_ALPHA_WEBGL, false);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
  }

  const model = new Float32Array(16);
  return {
    /** Set the text. Cheap when nothing changed. */
    set(lines) { paint(lines); },
    /** Draw at `pos` (metres, reference space), facing back along `yaw`. */
    draw(view, proj, pos, yaw) {
      if (shown === null) return;
      const c = Math.cos(yaw), s = Math.sin(yaw);
      model.set([c * PANEL_W, 0, -s * PANEL_W, 0,  0, PANEL_H, 0, 0,  s, 0, c, 0,  pos[0], pos[1], pos[2], 1]);
      gl.useProgram(prog);
      gl.bindBuffer(gl.ARRAY_BUFFER, buf);
      gl.enableVertexAttribArray(aXY);
      gl.vertexAttribPointer(aXY, 2, gl.FLOAT, false, 0, 0);
      gl.uniformMatrix4fv(uModel, false, model);
      gl.uniformMatrix4fv(uView, false, view);
      gl.uniformMatrix4fv(uProj, false, proj);
      gl.activeTexture(gl.TEXTURE0);
      gl.bindTexture(gl.TEXTURE_2D, tex);
      gl.uniform1i(uTex, 0);
      // On top of everything: a caption the duck can walk behind is a caption
      // that disappears at the moment it matters.
      gl.disable(gl.DEPTH_TEST);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
      gl.drawArrays(gl.TRIANGLES, 0, 6);
      gl.disable(gl.BLEND);
      gl.enable(gl.DEPTH_TEST);
    },
  };
}
