"""C4 path tint and edge lighting on the wide USB driving panel."""
from dataclasses import dataclass
import math

from cluster_config import EGO_FORWARD_M
from cluster_renderer import rl, rl_color

ON = (245, 138, 69)
OFF = (212, 207, 197)
HELD = (243, 178, 133)
BRAKE = (240, 56, 78)
BLINK = (66, 194, 133)


def side_light(x, height, color, phase=None):
    """C4 side_light wash, rim and outward sweep, scaled to the driving panel."""
    def glow(cx, rx, ry, opacity):
        rl.rl_push_matrix()
        rl.rl_translatef(cx, height / 2., 0.)
        rl.rl_scalef(1., ry / rx, 1.)
        rl.draw_circle_gradient(0, 0, rx, rl_color(color, round(255 * opacity)), clear)
        rl.rl_pop_matrix()

    pulse = math.sin(phase * math.pi) if phase is not None else 1.
    strength = (.62 if phase is not None else .5) * pulse
    clear = rl_color(color, 0)
    reach = height * (78. / 240.)
    glow(x, reach, height * .56, strength * (.95 if phase is not None else 1.05))
    if phase is not None:
        inside = (1. - phase)**3 * reach * 1.5
        glow(x - inside if x else inside, reach * .55, height * .3, .42 * pulse)
    bright = rl_color(color, round(255 * min(1., strength * 2.1)))
    rim = round(height * 4. / 240.)
    left = int(x - rim if x else 0)
    y, fade = round(height * .12), round(height * .21)
    rl.draw_rectangle_gradient_v(left, y, rim, fade, clear, bright)
    rl.draw_rectangle(left, y + fade, rim, height - 2 * (y + fade), bright)
    rl.draw_rectangle_gradient_v(left, height - y - fade, rim, fade, bright, clear)


def _smooth(x):
    x = min(1., max(0., x))
    return x * x * (3 - 2 * x)


@dataclass
class PathTint:
    """Same elapsed-time transitions as onroad_native road/path_tint.rs."""
    last: float | None = None
    driving: bool = False
    switched: float | None = None
    sweep: tuple[float, float, tuple[int, int, int]] | None = None
    own: float = 1.
    red: float = 0.
    touch: float = 0.
    taken: bool = False
    lit: bool = False
    run: float = 0.

    def update(self, state, now):
        dt = now - self.last if self.last is not None else 1.
        self.last = now
        driving = state.path_driving
        held = bool(driving and state.driver_override)
        drop = (state.path_slowdown_kph or 0.) if driving and not held else 0.
        reset = not -.02 <= dt <= .6
        if reset:
            self.switched = None
            self.touch = self.run = 0.
            self.taken, self.lit = held, drop > 3.
            self.own = float(not held)
        else:
            if driving != self.driving:
                self.switched = now
            dt = max(0., dt)
            self.touch = self.touch + dt if held else 0.
            self.taken = held and (self.taken or state.pedal_override or self.touch >= .199)
            self.own = min(1., max(0., self.own + (-dt / .3 if self.taken else dt / .75)))
            turns = drop < 1.2 if self.lit else drop > 3.
            self.run = self.run + dt if turns else 0.
            if self.run >= (.299 if self.lit else .149):
                self.lit, self.run = not self.lit, 0.
        goal = .3 + .48 * min(1., max(0., (drop - 3.) / 15.)) if self.lit else 0.
        tau = .35 if goal > self.red else .45
        self.red = goal if reset else goal + (self.red - goal) * math.exp(-dt / tau)
        if self.red < .004:
            self.red = 0.

        # On engagement and retake the light moves away from the car, on
        # disengagement it returns. Never resume an old sweep on reconnect.
        self.driving = driving
        self.sweep = None
        flow = (now - self.switched) / (.7 if driving else .5) if self.switched is not None else 1.
        if flow >= 1. and driving and not held:
            flow = self.own
        if 0. <= flow < 1.:
            center = 1 - (1 - flow)**3 if driving else (1 - flow)**3
            strength = .72 * math.sin(math.pi * (flow * .92 + .08))
            self.sweep = center, strength, HELD if driving else (230, 226, 218)

    def paint(self, u, driving):
        # u is screen height above the near end, normalized to [0,1].
        near, mid, far = (.24, .18, .07) if driving else (.12, .09, .03)
        base = near + (mid - near) * u / .55 if u < .55 else mid + (far - mid) * (u - .55) / .45
        if self.own == 1. and not self.red:
            return (ON if driving else OFF), base
        own = _smooth(((1 - (1 - self.own)**3) * 1.22 - u) / .22)
        slow = _smooth((u - 1 + self.red * 1.5) / .5)
        held = .2 - .05 * u / .55 if u < .55 else .15 - .09 * (u - .55) / .45
        alpha = held + (base - held) * own
        alpha += max(0., .2 + .02 * u - alpha) * slow
        rgb = tuple(round((a + (b - a) * own) * (1 - slow) + r * slow)
                    for a, b, r in zip(HELD, ON if driving else OFF, BRAKE))
        return rgb, alpha


def draw_path(strips, state, tint, project=None, bottom=None):
    """Interpolate vertex colours in a single batch. Never bridge a clipped row."""
    if not strips:
        return
    body = strips[0]
    rails = len(strips) == 3
    driving = state.path_driving
    rows = []
    for i, (a, b) in enumerate(zip(body.left, body.right)):
        if project:
            left, right = project(a), project(b)
            if left is None or right is None:
                continue
            y = (left[1] + right[1]) * .5
        else:
            left, right = (a.x, a.y, a.z), (b.x, b.y, b.z)
            y = 1. / max(1., a.y - EGO_FORWARD_M)
        rows.append((i, left, right, y))
    if len(rows) < 2:
        return
    far, near = min(r[3] for r in rows), max(r[3] for r in rows)
    if bottom is not None:
        near = min(near, bottom)
    # Use the same raw Raylib binding as the existing triangle strip renderer.
    raw = getattr(rl, "rl", None)
    vertex = getattr(raw, "rlVertex2f", rl.rl_vertex2f) if project else getattr(raw, "rlVertex3f", rl.rl_vertex3f)
    set_color = getattr(raw, "rlColor4ub", rl.rl_color4ub)
    previous = None
    rl.rl_begin(rl.RL_QUADS)
    try:
        for i, left, right, y in rows:
            u = max(0., (near - y) / max(.0001, near - far))
            color, alpha = tint.paint(u, driving)
            # Match the C4 edge falloff without stacking fourteen transparent strips.
            edge = 1. - (1. - alpha) * (1. - alpha * .15)**14
            gap = math.dist(left, right)
            reach = .294 if rails else min(.5, .658 / max(.5, body.right[i].x - body.left[i].x))
            inside = tuple((b - a) * reach for a, b in zip(left, right))
            mid = (*color, round(alpha * 255))
            outer = (*color, round(edge * 255))
            row = [(left, outer), (tuple(a + d for a, d in zip(left, inside)), mid),
                   (tuple(b - d for b, d in zip(right, inside)), mid), (right, outer)]
            if tint.sweep is not None:
                center, strength, light = tint.sweep
                radius = (1 - center) * .34 + (19. / max(1., near - far) if project else .07)
                fade = max(0., 1. - abs(u - center) / radius)
                glow = (*light, round(255 * strength * math.sin(math.pi * .5 * fade)**2))
                row.extend(((left, glow), (right, glow)))
            if rails:
                strength = 1. if driving else .72
                opacity = strength * (1. - .16 * u / .75) if u < .75 else (
                    .34 + (strength * .84 - .34) * (1 - u) / .25)
                opacity *= min(1., (y - far) / 65. if project else (1 - u) * 4)
                rail = (*(BRAKE if state.brake_lights else color), round(255 * opacity))
                if project:
                    half = min(4.68, max(1.15, gap * .0275))
                    edges = [(x + dx, py) for x, py in (left, right) for dx in (-half, half)]
                else:
                    edges = [(p.x, p.y, p.z) for s in strips[1:] for p in (s.left[i], s.right[i])]
                row.extend((p, rail) for p in edges)
            if previous is not None and i == last + 1:
                for k in (0, 1, 2, *range(4, len(row), 2)):
                    for point, rgba in (previous[k], previous[k+1], row[k+1], row[k]):
                        set_color(*rgba)
                        vertex(*point)
            last, previous = i, row
    finally:
        rl.rl_end()
