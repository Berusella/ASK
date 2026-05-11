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

def wireSphere(radius, slices, stacks):
    q = gluNewQuadric()
    gluQuadricNormals(q, GLU_SMOOTH)
    gluQuadricDrawStyle(q, GLU_LINE)
    gluSphere(q, radius, slices, stacks)


def wireCylinder(base, height, slices, stacks):
    q = gluNewQuadric()
    gluQuadricNormals(q, GLU_SMOOTH)
    gluQuadricDrawStyle(q, GLU_LINE)
    gluCylinder(q, base, base, height, slices, stacks)


class GLFrame:
    def __init__(self):
        self.origin = [0.0, 0.0, 0.0]

    def SetOrigin(self, x, y, z):
        self.origin = [x, y, z]

    def ApplyActorTransform(self):
        glTranslatef(*self.origin)



class Hand:

    _fi = [3, 2, 1, 0]

    _RATIO = (1.00, 0.80, 0.45)

    _LIM_ROOT   = ( -5,  75)
    _LIM_FIRST  = (  0,  90)
    _LIM_SECOND = (  0,  65)

    def __init__(self, obj):
        self.object = obj
        self.object.SetOrigin(0, 0, -1)


        self.root   = [0.0] * 4
        self.first  = [0.0] * 5
        self.second = [0.0] * 5

        self.root[0]=5;  self.first[0]=8;  self.second[0]=4
        self.root[1]=5;  self.first[1]=8;  self.second[1]=4
        self.root[2]=5;  self.first[2]=8;  self.second[2]=4
        self.root[3]=5;  self.first[3]=8;  self.second[3]=4
        self.first[4]=15; self.second[4]=10

        self.armDeg = 0.0

        self.selected_finger = 0


    def select_finger(self, f):
        self.selected_finger = max(0, min(3, f))

    def curl(self, delta):
        i = self._fi[self.selected_finger]
        r0, r1, r2 = self._RATIO

        self.root[i]   = max(self._LIM_ROOT[0],
                         min(self._LIM_ROOT[1],   self.root[i]   + delta * r0))
        self.first[i]  = max(self._LIM_FIRST[0],
                         min(self._LIM_FIRST[1],  self.first[i]  + delta * r1))
        self.second[i] = max(self._LIM_SECOND[0],
                         min(self._LIM_SECOND[1], self.second[i] + delta * r2))

    def _jc(self, joint_idx):
        fi = self._fi[self.selected_finger]
        if joint_idx == fi:
            glColor3ub(255, 220, 0)
        else:
            glColor3ub(220, 60, 60)

    def Render(self):
        glPushMatrix()
        glLineWidth(2)
        glRotatef(90, 1, 0, 0)   # dłoń przodem do kamery
        self.object.ApplyActorTransform()
        glTranslatef(0, 1, 0)



        glTranslatef(0, 0.2, 0)
        glRotatef(-90, 0, 0, 1)

        glLineWidth(1)
        glScalef(1.5, 1.5, -1.5)
        glTranslatef(0, 0, -3.2)
        glRotatef(self.armDeg, 1, 0, 0)

        glColor3ub(180, 50, 50)
        wireSphere(0.5, 40, 40)
        glTranslatef(0, 0, 0.5)


        glLineWidth(2)
        glTranslatef(0.08, 0, -0.6)
        glScalef(2/3, 2/3, -2/3)
        glTranslatef(-0.1, 0, -4.5)

        self._draw_little()
        self._draw_ring()
        self._draw_middle()
        self._draw_fore()

        self._draw_thumb()

        glPopMatrix()

    def _draw_little(self):
        fi = 0
        glPushMatrix()
        glTranslatef(1, -0.2, 1.1)
        glScalef(1.2, 1.2, 1.2)
        glRotatef(-33, 0, 1, 0)
        glTranslatef(0.95, 0.15, -0.45)
        glTranslatef(0, 0, 1.4)   # 0.35+0.45+0.6
        glScalef(1, 1, -1)

        glRotatef(self.root[fi], 1, 0, 0)
        self._jc(fi); wireSphere(0.2, 30, 30)
        glColor3ub(230, 230, 230); wireCylinder(0.15, 0.6, 10, 10)
        glTranslatef(0, 0, 0.6)

        glRotatef(self.first[fi], 1, 0, 0)
        self._jc(fi); wireSphere(0.15, 30, 30)
        glColor3ub(230, 230, 230); wireCylinder(0.15, 0.45, 10, 10)
        glTranslatef(0, 0, 0.45)

        glRotatef(self.second[fi], 1, 0, 0)
        self._jc(fi); wireSphere(0.15, 30, 30)
        glColor3ub(230, 230, 230); wireCylinder(0.15, 0.35, 10, 10)
        glTranslatef(0, 0, 0.35)
        glColor3ub(230, 230, 230); wireSphere(0.15, 10, 10)
        glPopMatrix()

    def _draw_ring(self):
        fi = 1
        glPushMatrix()
        glTranslatef(0.5, -0.1, 0.4)
        glScalef(1.2, 1.2, 1.2)
        glRotatef(-9, 0, 1, 0)
        glTranslatef(0.4, 0.35, -0.5)
        glTranslatef(0, 0, 2.2)   # 0.4+0.7+1.1
        glScalef(1, 1, -1)

        glRotatef(self.root[fi], 1, 0, 0)
        self._jc(fi); wireSphere(0.25, 30, 30)
        glColor3ub(230, 230, 230); wireCylinder(0.2, 1.1, 10, 10)
        glTranslatef(0, 0, 1.1)

        glRotatef(self.first[fi], 1, 0, 0)
        self._jc(fi); wireSphere(0.2, 30, 30)
        glColor3ub(230, 230, 230); wireCylinder(0.2, 0.7, 10, 10)
        glTranslatef(0, 0, 0.7)

        glRotatef(self.second[fi], 1, 0, 0)
        self._jc(fi); wireSphere(0.2, 30, 30)
        glColor3ub(230, 230, 230); wireCylinder(0.2, 0.4, 10, 10)
        glTranslatef(0, 0, 0.4)
        glColor3ub(230, 230, 230); wireSphere(0.2, 10, 10)
        glPopMatrix()

    def _draw_middle(self):
        fi = 2
        glPushMatrix()
        glScalef(1.2, 1.2, 1.2)
        glTranslatef(0.07, 0.35, -0.4)
        glTranslatef(0, 0, 2.5)
        glScalef(1, 1, -1)

        glRotatef(self.root[fi], 1, 0, 0)
        self._jc(fi); wireSphere(0.25, 30, 30)
        glColor3ub(230, 230, 230); wireCylinder(0.2, 1.3, 10, 10)
        glTranslatef(0, 0, 1.3)

        glRotatef(self.first[fi], 1, 0, 0)
        self._jc(fi); wireSphere(0.2, 30, 30)
        glColor3ub(230, 230, 230); wireCylinder(0.2, 0.7, 10, 10)
        glTranslatef(0, 0, 0.7)

        glRotatef(self.second[fi], 1, 0, 0)
        self._jc(fi); wireSphere(0.2, 30, 30)
        glColor3ub(230, 230, 230); wireCylinder(0.2, 0.5, 10, 10)
        glTranslatef(0, 0, 0.5)
        glColor3ub(230, 230, 230); wireSphere(0.2, 10, 10)
        glPopMatrix()

    def _draw_fore(self):
        fi = 3
        glPushMatrix()
        glTranslatef(-0.5, -0.1, 0.4)
        glScalef(1.2, 1.2, 1.2)
        glRotatef(12, 0, 1, 0)
        glTranslatef(-0.4, 0.5, -0.4)
        glTranslatef(0, 0, 2.15)   # 0.5+0.55+1.1
        glScalef(1, 1, -1)

        glRotatef(self.root[fi], 1, 0, 0)
        self._jc(fi); wireSphere(0.25, 30, 30)
        glColor3ub(230, 230, 230); wireCylinder(0.2, 1.1, 10, 10)
        glTranslatef(0, 0, 1.1)

        glRotatef(self.first[fi], 1, 0, 0)
        self._jc(fi); wireSphere(0.2, 30, 30)
        glColor3ub(230, 230, 230); wireCylinder(0.2, 0.55, 10, 10)
        glTranslatef(0, 0, 0.55)

        glRotatef(self.second[fi], 1, 0, 0)
        self._jc(fi); wireSphere(0.2, 30, 30)
        glColor3ub(230, 230, 230); wireCylinder(0.2, 0.5, 10, 10)
        glTranslatef(0, 0, 0.5)
        glColor3ub(230, 230, 230); wireSphere(0.2, 10, 10)
        glPopMatrix()

    def _draw_thumb(self):
        glPushMatrix()
        glTranslatef(-1.1, -0.1, 1.7)
        glScalef(1.2, 1.2, 1.2)
        glRotatef(60, 0, 1, 0)
        glTranslatef(-1.35, -0.05, -0.6)
        glTranslatef(0, 0, 1.2)
        glScalef(1, 1, -1)

        glColor3ub(180, 80, 80)
        glRotatef(self.first[4], 1, 0, 0)
        wireSphere(0.3, 25, 25)
        glColor3ub(200, 200, 200); wireCylinder(0.25, 0.7, 10, 10)
        glTranslatef(0, 0, 0.7)

        glRotatef(self.second[4], 1, 0, 0)
        glColor3ub(180, 80, 80); wireSphere(0.25, 20, 20)
        glColor3ub(200, 200, 200); wireCylinder(0.25, 0.5, 10, 10)
        glTranslatef(0, 0, 0.5)
        glColor3ub(200, 200, 200); wireSphere(0.25, 10, 10)
        glPopMatrix()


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

def main():
    pygame.init()
    W, H = 900, 700
    screen = pygame.display.set_mode((W, H), DOUBLEBUF | OPENGL)
    pygame.display.set_caption("Hand – PyOpenGL")

    setup_gl(W, H)

    wave_img  = load_wave_image(W, H)
    peace_img = load_peace_image(W, H)

    frame = GLFrame()
    hand  = Hand(frame)

    cam_x, cam_y =   0.0,   0.0
    cam_dist      = 12.0
    mouse_dn      = False
    last_m        = (0, 0)
    clock         = pygame.time.Clock()

    while True:
        dt = clock.tick(60)

        for ev in pygame.event.get():
            if ev.type == QUIT:
                pygame.quit(); sys.exit()
            elif ev.type == KEYDOWN:
                if ev.key == K_ESCAPE:
                    pygame.quit(); sys.exit()
                elif ev.key in FINGER_KEYS:
                    hand.select_finger(FINGER_KEYS[ev.key])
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

        pygame.display.flip()


if __name__ == "__main__":
    main()