import sys
import pygame
from pygame.locals import DOUBLEBUF, OPENGL, QUIT, KEYDOWN, MOUSEBUTTONDOWN, \
    MOUSEBUTTONUP, MOUSEMOTION, K_ESCAPE, K_UP, K_DOWN, K_SPACE, \
    K_w, K_a, K_s, K_d

from OpenGL.GL import (
    glPushMatrix, glPopMatrix,
    glTranslatef, glRotatef, glScalef,
    glColor3ub,
    glLineWidth,
    glMatrixMode, glLoadIdentity,
    glEnable, glDisable,
    glClear, glClearColor,
    glLightfv, glColorMaterial,
    GL_PROJECTION, GL_MODELVIEW,
    GL_DEPTH_TEST, GL_LIGHTING, GL_LIGHT0, GL_COLOR_MATERIAL,
    GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE,
    GL_POSITION, GL_AMBIENT, GL_DIFFUSE, GL_SPECULAR,
    GL_COLOR_BUFFER_BIT, GL_DEPTH_BUFFER_BIT,
    GL_RGBA, GL_UNSIGNED_BYTE,
)
from OpenGL.GL import glWindowPos2i, glDrawPixels
from OpenGL.GLU import (
    gluPerspective, gluNewQuadric, gluQuadricNormals,
    gluQuadricDrawStyle, gluCylinder, gluSphere,
    GLU_SMOOTH, GLU_LINE,
)

from hand_model import GLFrame, Hand, wireSphere, wireCylinder

import argparse

from board_link import BoardLink
from hand_driver import apply_snapshot
from overlay import StatusOverlay


FINGER_KEYS  = {
    pygame.K_1: 0,
    pygame.K_2: 1,
    pygame.K_3: 2,
    pygame.K_4: 3,
}

CURL_SPEED = 3.0

WAVE_SIZE = 200

def load_peace_image(w, h):
    try:
        img = pygame.image.load("peace.jpg").convert_alpha()
        img = pygame.transform.scale(img, (WAVE_SIZE, WAVE_SIZE))
        surf = pygame.Surface((w, h), pygame.SRCALPHA)
        surf.fill((0, 0, 0, 0))
        surf.blit(img, (10, 10))
        return surf
    except Exception as e:
        print(f"[WARN] Nie można wczytać peace.jpg: {e}")
        return None


def is_peace(hand):
    for fi in [3, 2]:
        if hand.root[fi] > 8 or hand.first[fi] > 12:
            return False
    for fi in [1, 0]:
        if hand.first[fi] < 65:
            return False
    return True


def load_wave_image(w, h):
    try:
        img = pygame.image.load("wave.jpg").convert_alpha()
        img = pygame.transform.scale(img, (WAVE_SIZE, WAVE_SIZE))
        surf = pygame.Surface((w, h), pygame.SRCALPHA)
        surf.fill((0, 0, 0, 0))
        surf.blit(img, (10, 10))
        return surf
    except Exception as e:
        print(f"[WARN] Nie można wczytać wave.jpg: {e}")
        return None


def is_wave(hand):
    for i in range(4):
        if hand.root[i] > 8 or hand.first[i] > 12:
            return False
    return True


def draw_overlay(surf_rgba, w, h):
    from OpenGL.GL import GL_BLEND, GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA
    from OpenGL.GL import glBlendFunc, glEnable as glEn, glDisable as glDis
    raw = pygame.image.tostring(surf_rgba, "RGBA", True)
    glDisable(GL_DEPTH_TEST)
    glDisable(GL_LIGHTING)
    glEn(GL_BLEND)
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)
    glWindowPos2i(0, 0)
    glDrawPixels(w, h, GL_RGBA, GL_UNSIGNED_BYTE, raw)
    glDis(GL_BLEND)
    glEnable(GL_DEPTH_TEST)
    glEnable(GL_LIGHTING)

def setup_gl(w, h):
    glEnable(GL_DEPTH_TEST)
    glEnable(GL_LIGHTING)
    glEnable(GL_LIGHT0)
    glEnable(GL_COLOR_MATERIAL)
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE)
    glLightfv(GL_LIGHT0, GL_POSITION, [2, 3, 4, 0])
    glLightfv(GL_LIGHT0, GL_AMBIENT,  [0.3, 0.3, 0.3, 1])
    glLightfv(GL_LIGHT0, GL_DIFFUSE,  [1,   1,   1,   1])
    glLightfv(GL_LIGHT0, GL_SPECULAR, [0.4, 0.4, 0.4, 1])
    set_proj(w, h)


def set_proj(w, h):
    glMatrixMode(GL_PROJECTION)
    glLoadIdentity()
    gluPerspective(45.0, w / max(h, 1), 0.1, 200.0)
    glMatrixMode(GL_MODELVIEW)

def _parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--port", default="COM5",
                   help="Serial port for the sensor board (default: COM5)")
    p.add_argument("--no-board", action="store_true",
                   help="Skip serial; keyboard-only mode")
    return p.parse_args()


def main():
    args = _parse_args()

    pygame.init()
    W, H = 900, 700
    screen = pygame.display.set_mode((W, H), DOUBLEBUF | OPENGL)
    pygame.display.set_caption("Hand – PyOpenGL")

    setup_gl(W, H)

    wave_img  = load_wave_image(W, H)
    peace_img = load_peace_image(W, H)

    frame = GLFrame()
    hand  = Hand(frame)

    link = None if args.no_board else BoardLink(args.port)
    if link is not None:
        try:
            link.start()
        except Exception as e:
            print(f"[WARN] Could not start BoardLink: {e}")
            link = None

    overlay = StatusOverlay(W, H)

    cam_x, cam_y =   0.0,   0.0
    cam_dist      = 12.0
    clock         = pygame.time.Clock()

    try:
        while True:
            clock.tick(60)

            for ev in pygame.event.get():
                if ev.type == QUIT:
                    return
                elif ev.type == KEYDOWN:
                    if ev.key == K_ESCAPE:
                        return
                    elif ev.key in FINGER_KEYS:
                        hand.select_finger(FINGER_KEYS[ev.key])
                    elif ev.key == K_SPACE and link is not None:
                        link.send("ZERO")
                elif ev.type == MOUSEBUTTONDOWN:
                    if ev.button == 4:
                        cam_dist = max(cam_dist - 0.5, 2.0)
                    elif ev.button == 5:
                        cam_dist = min(cam_dist + 0.5, 50.0)

            keys = pygame.key.get_pressed()
            if keys[K_DOWN]:
                hand.curl(+CURL_SPEED)
            if keys[K_UP]:
                hand.curl(-CURL_SPEED)
            CAM_SPEED = 1.5
            if keys[K_a]: cam_y -= CAM_SPEED
            if keys[K_d]: cam_y += CAM_SPEED
            if keys[K_w]: cam_x -= CAM_SPEED
            if keys[K_s]: cam_x += CAM_SPEED

            if link is not None:
                snap = link.snapshot()
                if snap.connected:
                    apply_snapshot(hand, snap)
                overlay_surf = overlay.build(snap, args.port)
            else:
                overlay_surf = None

            glClearColor(0.07, 0.07, 0.12, 1.0)
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
            glLoadIdentity()
            glTranslatef(0,  1.5, -cam_dist)
            glRotatef(cam_x, 1, 0, 0)
            glRotatef(cam_y, 0, 1, 0)
            hand.Render()

            if wave_img is not None and is_wave(hand):
                draw_overlay(wave_img, W, H)
            elif peace_img is not None and is_peace(hand):
                draw_overlay(peace_img, W, H)

            if overlay_surf is not None:
                draw_overlay(overlay_surf, W, H)

            pygame.display.flip()
    finally:
        if link is not None:
            link.stop()
        pygame.quit()
        sys.exit()


if __name__ == "__main__":
    main()