"""3-D hand model: GLFrame and Hand.

OpenGL imports are deferred into function bodies so that
``import hand_model`` works even when PyOpenGL is not installed,
as long as Render / wireSphere / wireCylinder are never called.
"""

from __future__ import annotations


# ---------------------------------------------------------------------------
# Wire-frame helpers (lazy OpenGL)
# ---------------------------------------------------------------------------

def wireSphere(radius, slices, stacks):
    from OpenGL.GLU import (  # noqa: PLC0415
        gluNewQuadric, gluQuadricNormals,
        gluQuadricDrawStyle, gluSphere,
        GLU_SMOOTH, GLU_LINE,
    )
    q = gluNewQuadric()
    gluQuadricNormals(q, GLU_SMOOTH)
    gluQuadricDrawStyle(q, GLU_LINE)
    gluSphere(q, radius, slices, stacks)


def wireCylinder(base, height, slices, stacks):
    from OpenGL.GLU import (  # noqa: PLC0415
        gluNewQuadric, gluQuadricNormals,
        gluQuadricDrawStyle, gluCylinder,
        GLU_SMOOTH, GLU_LINE,
    )
    q = gluNewQuadric()
    gluQuadricNormals(q, GLU_SMOOTH)
    gluQuadricDrawStyle(q, GLU_LINE)
    gluCylinder(q, base, base, height, slices, stacks)


# ---------------------------------------------------------------------------
# GLFrame
# ---------------------------------------------------------------------------

class GLFrame:
    def __init__(self):
        self.origin = [0.0, 0.0, 0.0]

    def SetOrigin(self, x, y, z):
        self.origin = [x, y, z]

    def ApplyActorTransform(self):
        from OpenGL.GL import glTranslatef  # noqa: PLC0415
        glTranslatef(*self.origin)


# ---------------------------------------------------------------------------
# Hand
# ---------------------------------------------------------------------------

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
        from OpenGL.GL import glColor3ub  # noqa: PLC0415
        fi = self._fi[self.selected_finger]
        if joint_idx == fi:
            glColor3ub(255, 220, 0)
        else:
            glColor3ub(220, 60, 60)

    def Render(self):
        from OpenGL.GL import (  # noqa: PLC0415
            glPushMatrix, glPopMatrix,
            glTranslatef, glRotatef, glScalef,
            glLineWidth,
        )
        glPushMatrix()
        glLineWidth(2)
        glRotatef(90, 1, 0, 0)
        self.object.ApplyActorTransform()
        glTranslatef(0, 1, 0)

        glTranslatef(0, 0.2, 0)
        glRotatef(-90, 0, 0, 1)

        glLineWidth(1)
        glScalef(1.5, 1.5, -1.5)
        glTranslatef(0, 0, -3.2)
        glRotatef(self.armDeg, 1, 0, 0)

        from OpenGL.GL import glColor3ub  # noqa: PLC0415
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
        from OpenGL.GL import (  # noqa: PLC0415
            glPushMatrix, glPopMatrix,
            glTranslatef, glRotatef, glScalef,
            glColor3ub,
        )
        fi = 0
        glPushMatrix()
        glTranslatef(1, -0.2, 1.1)
        glScalef(1.2, 1.2, 1.2)
        glRotatef(-33, 0, 1, 0)
        glTranslatef(0.95, 0.15, -0.45)
        glTranslatef(0, 0, 1.4)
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
        from OpenGL.GL import (  # noqa: PLC0415
            glPushMatrix, glPopMatrix,
            glTranslatef, glRotatef, glScalef,
            glColor3ub,
        )
        fi = 1
        glPushMatrix()
        glTranslatef(0.5, -0.1, 0.4)
        glScalef(1.2, 1.2, 1.2)
        glRotatef(-9, 0, 1, 0)
        glTranslatef(0.4, 0.35, -0.5)
        glTranslatef(0, 0, 2.2)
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
        from OpenGL.GL import (  # noqa: PLC0415
            glPushMatrix, glPopMatrix,
            glTranslatef, glRotatef, glScalef,
            glColor3ub,
        )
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
        from OpenGL.GL import (  # noqa: PLC0415
            glPushMatrix, glPopMatrix,
            glTranslatef, glRotatef, glScalef,
            glColor3ub,
        )
        fi = 3
        glPushMatrix()
        glTranslatef(-0.5, -0.1, 0.4)
        glScalef(1.2, 1.2, 1.2)
        glRotatef(12, 0, 1, 0)
        glTranslatef(-0.4, 0.5, -0.4)
        glTranslatef(0, 0, 2.15)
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
        from OpenGL.GL import (  # noqa: PLC0415
            glPushMatrix, glPopMatrix,
            glTranslatef, glRotatef, glScalef,
            glColor3ub,
        )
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
