/**
 * Legacy Vision 로비 ambient 그래픽 포트.
 * 원본 `js/pages/vision_background.js`의 입자·연결선 메시 알고리즘과 색 역할을 그대로 사용하되,
 * Solid 마운트/해제에 맞춰 수명주기와 ResizeObserver 정리, 테마 토큰 갱신을 추가했다.
 * 색은 `drive-workspace.tokens.json`의 ambient 토큰에서 읽어 라이트/다크 모두 대비를 맞춘다.
 */
export interface VisionLobbyAmbient {
  setActive(active: boolean): void;
  destroy(): void;
}

interface Particle {
  x: number;
  y: number;
  vx: number;
  vy: number;
  r: number;
  accent: boolean;
}

interface AmbientPalette {
  warm: string;
  cool: string;
}

export function createVisionLobbyAmbient(
  stage: HTMLElement,
  canvas: HTMLCanvasElement,
  initialActive: boolean,
): VisionLobbyAmbient {
  const context = canvas.getContext('2d', { alpha: true });
  if (!context) {
    return { setActive() {}, destroy() {} };
  }
  const ctx: CanvasRenderingContext2D = context;

  const reduceMotion = window.matchMedia?.('(prefers-reduced-motion: reduce)');
  let particles: Particle[] = [];
  let width = 0;
  let height = 0;
  let dpr = 1;
  let rafId = 0;
  let active = initialActive;
  let destroyed = false;
  let resizeObserver: ResizeObserver | null = null;
  let themeObserver: MutationObserver | null = null;

  const rand = (min: number, max: number): number => min + Math.random() * (max - min);

  function readPalette(): AmbientPalette {
    const style = getComputedStyle(stage);
    return {
      warm: style.getPropertyValue('--cw-drive-workspace-ambient-warm').trim() || 'CanvasText',
      cool: style.getPropertyValue('--cw-drive-workspace-ambient-cool').trim() || 'CanvasText',
    };
  }

  let palette = readPalette();

  const shouldAnimate = (): boolean => !destroyed && !document.hidden && active && !reduceMotion?.matches;

  function seedParticles(): void {
    const area = width * height;
    const portrait = height > width;
    const density = portrait ? 13200 : 15000;
    const count = Math.round(Math.min(88, Math.max(portrait ? 42 : 48, area / density)));
    particles = Array.from({ length: count }, (_, index) => {
      const accent = index % 3 === 0 || Math.random() > 0.54;
      const slow = index % 7 === 0;
      return {
        x: rand(0, width),
        y: rand(0, height),
        vx: rand(-0.16, 0.16) * (slow ? 0.45 : 1),
        vy: rand(-0.13, 0.13) * (slow ? 0.45 : 1),
        r: accent ? rand(1.15, 1.9) : rand(0.85, 1.35),
        accent,
      };
    });
  }

  function resizeCanvas(): void {
    const rect = stage.getBoundingClientRect();
    const nextWidth = Math.max(1, Math.round(rect.width));
    const nextHeight = Math.max(1, Math.round(rect.height));
    const nextDpr = Math.min(window.devicePixelRatio || 1, 2);
    const changed = nextWidth !== width || nextHeight !== height || nextDpr !== dpr;
    if (!changed && particles.length) return;

    width = nextWidth;
    height = nextHeight;
    dpr = nextDpr;
    canvas.width = Math.max(1, Math.round(width * dpr));
    canvas.height = Math.max(1, Math.round(height * dpr));
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    seedParticles();
  }

  function moveParticle(p: Particle): void {
    p.x += p.vx;
    p.y += p.vy;
    if (p.x < -24) p.x = width + 24;
    if (p.x > width + 24) p.x = -24;
    if (p.y < -24) p.y = height + 24;
    if (p.y > height + 24) p.y = -24;
  }

  function drawBackgroundMesh(): void {
    const centerX = width * 0.5;
    const centerY = height * 0.5;
    const longSide = Math.max(width, height);

    ctx.save();
    ctx.lineWidth = 1;

    const axis = [
      { angle: -0.32, alpha: 0.18, warm: true, scale: 0.66 },
      { angle: 0.28, alpha: 0.12, warm: false, scale: 0.56 },
      { angle: -0.05, alpha: 0.1, warm: true, scale: 0.44 },
    ];

    for (const line of axis) {
      const len = longSide * line.scale;
      const dx = Math.cos(line.angle) * len * 0.5;
      const dy = Math.sin(line.angle) * len * 0.5;
      const gradient = ctx.createLinearGradient(centerX - dx, centerY - dy, centerX + dx, centerY + dy);
      gradient.addColorStop(0, 'transparent');
      gradient.addColorStop(0.5, line.warm ? palette.warm : palette.cool);
      gradient.addColorStop(1, 'transparent');
      ctx.globalAlpha = 0.65 * line.alpha;
      ctx.strokeStyle = gradient;
      ctx.beginPath();
      ctx.moveTo(centerX - dx, centerY - dy);
      ctx.lineTo(centerX + dx, centerY + dy);
      ctx.stroke();
    }

    ctx.restore();
  }

  function drawFrame(): void {
    if (destroyed) return;
    ctx.clearRect(0, 0, width, height);
    drawBackgroundMesh();

    const maxDistance = Math.min(188, Math.max(118, Math.min(width, height) * 0.28));
    const maxDistanceSquared = maxDistance * maxDistance;
    for (let i = 0; i < particles.length; i += 1) {
      const a = particles[i];
      for (let j = i + 1; j < particles.length; j += 1) {
        const b = particles[j];
        const dx = a.x - b.x;
        const dy = a.y - b.y;
        const squared = dx * dx + dy * dy;
        if (squared > maxDistanceSquared) continue;
        const t = 1 - Math.sqrt(squared) / maxDistance;
        const warm = a.accent || b.accent;
        ctx.globalAlpha = t * (warm ? 0.3 : 0.18);
        ctx.strokeStyle = warm ? palette.warm : palette.cool;
        ctx.lineWidth = warm && t > 0.68 ? 1.15 : 1;
        ctx.beginPath();
        ctx.moveTo(a.x, a.y);
        ctx.lineTo(b.x, b.y);
        ctx.stroke();
      }
    }

    for (const p of particles) {
      ctx.globalAlpha = p.accent ? 0.88 : 0.56;
      ctx.fillStyle = p.accent ? palette.warm : palette.cool;
      ctx.beginPath();
      ctx.arc(p.x, p.y, p.r, 0, Math.PI * 2);
      ctx.fill();
      if (active && !reduceMotion?.matches) moveParticle(p);
    }

    ctx.globalAlpha = 1;
  }

  function renderLoop(): void {
    rafId = 0;
    if (!shouldAnimate()) return;
    if (Math.min(window.devicePixelRatio || 1, 2) !== dpr) resizeCanvas();
    drawFrame();
    if (shouldAnimate()) rafId = requestAnimationFrame(renderLoop);
  }

  function startLoop(): void {
    if (rafId || destroyed || !shouldAnimate()) return;
    rafId = requestAnimationFrame(renderLoop);
  }

  function stopLoop(): void {
    if (rafId) {
      cancelAnimationFrame(rafId);
      rafId = 0;
    }
  }

  function refreshPalette(): void {
    palette = readPalette();
    drawFrame();
    if (shouldAnimate() && !rafId) startLoop();
  }

  function handleResize(): void {
    resizeCanvas();
    drawFrame();
    if (shouldAnimate() && !rafId) startLoop();
  }

  function handleMotionPreference(): void {
    if (shouldAnimate()) startLoop();
    else {
      stopLoop();
      drawFrame();
    }
  }

  resizeCanvas();
  drawFrame();
  startLoop();

  if (typeof ResizeObserver !== 'undefined') {
    resizeObserver = new ResizeObserver(handleResize);
    resizeObserver.observe(stage);
  }

  if (typeof MutationObserver !== 'undefined') {
    themeObserver = new MutationObserver(refreshPalette);
    themeObserver.observe(document.documentElement, {
      attributes: true,
      attributeFilter: ['data-theme', 'data-contrast'],
    });
  }

  document.addEventListener('visibilitychange', handleMotionPreference);
  if (!resizeObserver) window.addEventListener('resize', handleResize);
  reduceMotion?.addEventListener?.('change', handleMotionPreference);

  return {
    setActive(next: boolean) {
      if (destroyed || active === next) return;
      active = next;
      if (shouldAnimate()) startLoop();
      else {
        stopLoop();
        drawFrame();
      }
    },
    destroy() {
      destroyed = true;
      stopLoop();
      document.removeEventListener('visibilitychange', handleMotionPreference);
      window.removeEventListener('resize', handleResize);
      resizeObserver?.disconnect();
      resizeObserver = null;
      themeObserver?.disconnect();
      themeObserver = null;
      reduceMotion?.removeEventListener?.('change', handleMotionPreference);
    },
  };
}
