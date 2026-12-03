"""Pygame: a flat view drawn live, one surface per instant."""

import numpy as np

from .flat import projected

SIZE = 640


class View:
    def __init__(self, static, camera, *, title=None):
        # Lazy import: the drawing library loads with the first view
        import pygame

        self.pg = pygame
        pygame.init()
        self.screen = pygame.display.set_mode((SIZE, SIZE))
        pygame.display.set_caption(title or "minilink")
        self.static = static
        self.camera = camera
        self.centre = camera.target

    def to_pixels(self, p):
        """World plot-plane points to pixels, y up."""
        i, j = self.camera.plot_axes
        s = SIZE / (2.0 * self.camera.scale)
        px = (p[:, 0] - self.centre[i]) * s + SIZE / 2
        py = SIZE / 2 - (p[:, 1] - self.centre[j]) * s
        return np.column_stack([px, py])

    def draw(self, inst):
        pg, screen = self.pg, self.screen
        if self.camera.follow is not None:
            self.centre = inst.poses[self.camera.follow][:3, 3]
        screen.fill((255, 255, 255))
        drawn = [(s, inst.poses[f]) for s, f in self.static] + inst.dynamic
        for shape, pose in drawn:
            p = self.to_pixels(projected(shape, pose, self.camera.plot_axes))
            color = rgb(shape.color)
            if shape.kind == "point":
                pg.draw.circle(screen, color, p[0], max(2, int(shape.size)))
            elif shape.kind == "line" and len(p) >= 2:
                pg.draw.lines(screen, color, False, p, max(1, int(getattr(shape, "width", 1))))
            elif len(p) >= 3:
                pg.draw.polygon(screen, color, p)
        pg.display.flip()
        return len(drawn)

    def live(self, inst):
        self.draw(inst)
        quit_ = any(e.type == self.pg.QUIT for e in self.pg.event.get(self.pg.QUIT))
        return {"quit": quit_}

    def close(self):
        self.pg.display.quit()


def rgb(color):
    from matplotlib.colors import to_rgb

    return tuple(int(255 * c) for c in to_rgb(color))
