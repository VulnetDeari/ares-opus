// Small DOM and canvas helpers for the dashboard.

export function el(tag, properties = {}, ...children) {
  const node = document.createElement(tag);
  for (const [key, value] of Object.entries(properties)) {
    if (key in node && key !== 'list') node[key] = value;
    else node.setAttribute(key, value);
  }
  node.append(...children);
  return node;
}

// Returns a function that writes only when the value has changed.
export function writer(write) {
  let last;
  return (value) => {
    if (value === last) return;
    last = value;
    write(value);
  };
}

export const textWriter = (node) => writer((value) => { node.textContent = value; });

// Matches the canvas resolution to its CSS size. Returns null while the canvas is hidden.
export function prepareCanvas(canvas) {
  const { clientWidth: width, clientHeight: height } = canvas;
  if (!width || !height) return null;
  const ratio = Math.min(window.devicePixelRatio, 2);
  if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.clearRect(0, 0, width, height);
  return { ctx, width, height };
}

// Canvas drawings use the same color tokens as the stylesheet.
export function readPalette() {
  const style = getComputedStyle(document.documentElement);
  const color = (name) => style.getPropertyValue(`--${name}`).trim();
  return Object.fromEntries(['text', 'muted', 'line', 'line-strong', 'control', 'accent', 'accent-text', 'info', 'ok', 'warn', 'error', 'mono']
    .map((name) => [name, color(name)]));
}
