"""Пробник посадки TT-мотора 1:48 -> STEP (для Компас-3D) и STL.

Та же геометрия, что в tt_motor_probe.scad (OpenSCAD не умеет STEP).
Запуск:  python tt_motor_probe.py   (нужен пакет cadquery)

Печать плашмя. Сторона стола (z = 0) прилегает к грани редуктора, из которой выходит вал.
Вид сверху = вид на эту грань: моторчик снизу, ушко сверху.
Начало координат: левый нижний угол жёлтой грани (нижний край — со стороны моторчика).
Справа калибровочная полоска: отверстия 3.0 / 3.2 / 3.4 / 3.6 мм — подобрать посадку M3 на A1.
"""
from pathlib import Path

import cadquery as cq

# ---- Замеры мотора, мм. measured = True, когда всё снято штангенциркулем ----
# Сейчас грубые оценки по фото.
measured = False
face_w = 22.0           # ширина грани
face_l = 34.5           # длина жёлтой грани от края у моторчика до края у ушка (без ушка)

shaft_x, shaft_y = 9.8, 24.0        # ось вала от левого края / от края у моторчика

peg_d = 3.8             # штырёк-фиксатор, 0 = нет
peg_h = 1.5             # насколько выступает над гранью
peg_x, peg_y = 11.5, 14.0

mount_d = 3.0           # сквозные крепёжные отверстия редуктора
mount_pos = [(4.9, 8.0), (20.3, 8.0)]

# ---- Печать: Bambu Lab A1, PLA ----
plate_t = 4.0
margin = 3.0
bolt_clear = 0.4
shaft_clear_d = 8.0
peg_clear = 0.4
nut_af = 5.5 + 0.3      # гайка M3 под ключ + зазор
nut_depth = 2.6
engrave = 0.4
cal_w = 10.0
cal_d = [3.0, 3.2, 3.4, 3.6]

plate_x0 = -margin
plate_w = face_w + 2 * margin + cal_w
plate_h = face_l + margin


def top():
    """Рабочая плоскость на верхней грани пластины (z = plate_t)."""
    return cq.Workplane("XY").workplane(offset=plate_t)


def cut_through(body, pts, d):
    return body.cut(cq.Workplane("XY").pushPoints(pts).circle(d / 2).extrude(plate_t))


def engrave_text(body, s, size, x, y):
    t = (top().center(x, y)
         .text(s, size, -engrave, halign="center", valign="center", combine=False))
    return body.cut(t)


body = cq.Workplane("XY").box(plate_w, plate_h, plate_t, centered=False).translate((plate_x0, 0, 0))

# контур грани (гравировка сверху)
ring = (top().center(face_w / 2, face_l / 2).rect(face_w, face_l)
        .extrude(-engrave)
        .cut(top().center(face_w / 2, face_l / 2).rect(face_w - 1.2, face_l - 1.2).extrude(-engrave)))
body = body.cut(ring)

# вал
body = cut_through(body, [(shaft_x, shaft_y)], shaft_clear_d)

# штырёк: глухое углубление со стороны стола
if peg_d > 0:
    body = body.cut(cq.Workplane("XY").center(peg_x, peg_y)
                    .circle((peg_d + peg_clear) / 2).extrude(peg_h + 0.5))

# крепёж: сквозное + шестигранный карман под гайку сверху
body = cut_through(body, mount_pos, mount_d + bolt_clear)
for x, y in mount_pos:
    body = body.cut(top().center(x, y).polygon(6, nut_af / 0.8660254).extrude(-nut_depth))

body = engrave_text(body, "MOTOR", 2.2, face_w / 2, 2)
if not measured:
    body = engrave_text(body, "DRAFT", 2.5, face_w / 2 + 4, face_l - 4)

# калибровочная полоска
cx = face_w + margin + cal_w / 2
for i, d in enumerate(cal_d):
    y = 4 + i * (plate_h - 12) / (len(cal_d) - 1)
    body = cut_through(body, [(cx, y)], d)
    body = engrave_text(body, f"{d:.1f}", 2, cx, y + d / 2 + 2)

out = Path(__file__).with_suffix("")
cq.exporters.export(body, str(out) + ".step")
cq.exporters.export(body, str(out) + ".stl", tolerance=0.01, angularTolerance=0.1)
bb = body.val().BoundingBox()
print(f"OK {out}.step  {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm, valid={body.val().isValid()}")
