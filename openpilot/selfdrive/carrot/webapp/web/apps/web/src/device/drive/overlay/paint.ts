import type { Point } from './projection';
import type { Shape } from './scene';

// Bend through the middle of each span. The few model points stay invisible and
// the curve can never swing outside of them.
function trace(ctx: CanvasRenderingContext2D, points: Point[], join: boolean) {
  const [first] = points;
  if (join) ctx.lineTo(first.x, first.y);
  else ctx.moveTo(first.x, first.y);
  for (let i = 1; i < points.length - 1; i++) {
    const [current, next] = [points[i], points[i + 1]];
    ctx.quadraticCurveTo(current.x, current.y, (current.x + next.x) / 2, (current.y + next.y) / 2);
  }
  const last = points.at(-1)!;
  ctx.lineTo(last.x, last.y);
}

export function paint(ctx: CanvasRenderingContext2D, shapes: Shape[], font: string) {
  const { width, height } = ctx.canvas;
  const scale = Math.min(2, Math.max(0.45, width / 1344));
  ctx.setTransform(1, 0, 0, 1, 0, 0);
  ctx.clearRect(0, 0, width, height);
  ctx.lineJoin = 'round';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  function write(text: string, x: number, y: number, size: number) {
    ctx.font = `800 ${size}px ${font}`;
    ctx.lineWidth = size / 9;
    ctx.strokeStyle = 'black';
    ctx.fillStyle = 'white';
    ctx.strokeText(text, x, y);
    ctx.fillText(text, x, y);
  }
  for (const shape of shapes) {
    ctx.save();
    if (shape.kind === 'area') {
      const { left, right } = shape.ribbon;
      if (left.length > 1) {
        ctx.beginPath();
        trace(ctx, left, false);
        trace(ctx, [...right].reverse(), true);
        ctx.closePath();
        let fill: string | CanvasGradient = shape.fill;
        if (shape.fade) {
          fill = ctx.createLinearGradient(0, height, 0, height * 0.32);
          fill.addColorStop(0, shape.fill);
          fill.addColorStop(1, 'transparent');
        }
        ctx.globalAlpha = shape.alpha;
        ctx.fillStyle = fill;
        ctx.fill();
        if (shape.stroke) {
          ctx.globalAlpha = shape.strokeAlpha ?? 1;
          ctx.strokeStyle = shape.stroke;
          ctx.lineWidth = (shape.width ?? 1) * scale;
          ctx.stroke();
        }
      }
    } else if (shape.kind === 'line') {
      if (shape.points.length > 1) {
        ctx.beginPath();
        trace(ctx, shape.points, false);
        ctx.globalAlpha = shape.alpha;
        ctx.strokeStyle = shape.stroke;
        ctx.lineWidth = shape.width * scale;
        ctx.setLineDash((shape.dash ?? []).map(v => v * scale));
        ctx.lineDashOffset = (shape.offset ?? 0) * scale;
        ctx.stroke();
      }
    } else if (shape.kind === 'box') {
      ctx.beginPath();
      if (ctx.roundRect) ctx.roundRect(shape.x, shape.y, shape.width, shape.height, shape.radius);
      else ctx.rect(shape.x, shape.y, shape.width, shape.height);
      // The path would cover the vehicle it follows.
      ctx.globalCompositeOperation = 'destination-out';
      ctx.fill();
      ctx.globalCompositeOperation = 'source-over';
      ctx.globalAlpha = 0.2;
      ctx.fillStyle = 'black';
      ctx.fill();
      ctx.globalAlpha = 0.96;
      ctx.strokeStyle = shape.stroke;
      ctx.lineWidth = shape.lineWidth;
      ctx.stroke();
    } else if (shape.kind === 'badge') {
      ctx.font = `800 ${shape.size}px ${font}`;
      const wide = Math.max(shape.size * 1.3, ctx.measureText(shape.text).width + shape.size * 0.6);
      const tall = shape.size * 1.1;
      ctx.beginPath();
      if (ctx.roundRect) ctx.roundRect(shape.x - wide / 2, shape.y - tall / 2, wide, tall, shape.size * 0.3);
      else ctx.rect(shape.x - wide / 2, shape.y - tall / 2, wide, tall);
      ctx.globalAlpha = 0.92;
      ctx.fillStyle = shape.fill;
      ctx.fill();
      ctx.globalAlpha = 1;
      write(shape.text, shape.x, shape.y + shape.size * 0.04, shape.size);
    } else {
      write(shape.text, shape.x, shape.y, shape.size);
    }
    ctx.restore();
  }
}
