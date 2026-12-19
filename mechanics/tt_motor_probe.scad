// Пробник посадки TT-мотора 1:48 (двусторонний вал) на стенку крепления.
// Печать плашмя. Сторона стола прилегает к грани редуктора, из которой выходит вал.
// Вид сверху = вид на эту грань: моторчик снизу, ушко сверху.
// Начало координат: левый нижний угол жёлтой грани (нижний край — со стороны моторчика).
// Справа калибровочная полоска: отверстия 3.0 / 3.2 / 3.4 / 3.6 мм — подобрать посадку M3 на A1.

// ---- Замеры мотора, мм. Поставить measured = true, когда все значения сняты штангенциркулем ----
// Сейчас стоят грубые оценки по фото, печатать с ними нельзя.
measured      = false;
face_w        = 22;     // ширина грани
face_l        = 34.5;   // длина жёлтой грани от края у моторчика до края у ушка (без ушка)

shaft_x       = 9.8;    // ось вала: от левого края
shaft_y       = 24;     //           от края у моторчика

peg_d         = 3.8;    // штырёк-фиксатор, 0 = нет
peg_h         = 1.5;    // насколько выступает над гранью
peg_x         = 11.5;
peg_y         = 14;

mount_d       = 3.0;    // сквозные крепёжные отверстия редуктора (маленькие рядом со стяжными винтами)
mount_pos     = [[4.9, 8], [20.3, 8]];   // [x, y] каждого отверстия

screw_head_d  = 0;      // головки стяжных винтов корпуса: выемка, если выступают; 0 = не нужно (утоплены)
screw_head_h  = 0.8;
screw_pos     = [[8.2, 5.7], [18.6, 5.7]];

tab_hole_d    = 0;      // отверстие в ушке, 0 = не использовать (ушко посередине толщины, до пластины не достаёт)
tab_hole_x    = 9.4;
tab_hole_y    = 35;     // от края у моторчика

// ---- Печать: Bambu Lab A1, PLA ----
plate_t       = 4;
margin        = 3;
bolt_clear    = 0.4;        // зазор отверстий под винты
shaft_clear_d = 8;          // отверстие под вал
peg_clear     = 0.4;
nut_af        = 5.5 + 0.3;  // гайка M3, размер под ключ + зазор
nut_depth     = 2.6;
engrave       = 0.4;
cal_w         = 10;         // ширина калибровочной полоски
cal_d         = [3.0, 3.2, 3.4, 3.6];
cal_label     = ["3.0", "3.2", "3.4", "3.6"];
$fn = 64;

// пластина начинается ровно у края со стороны моторчика: ниже торчит моторчик
plate_x0 = -margin;
plate_w  = face_w + 2 * margin + cal_w;
plate_h  = max(face_l, tab_hole_y + tab_hole_d / 2) + margin;

module hex_pocket(af, h) cylinder(d = af / cos(30), h = h, $fn = 6);

module engraved_text(s, size, rot = 0) {
    translate([0, 0, plate_t - engrave])
        linear_extrude(engrave + 0.01)
            rotate(rot) text(s, size = size, halign = "center", valign = "center");
}

module through(d) translate([0, 0, -1]) cylinder(d = d, h = plate_t + 2);

difference() {
    translate([plate_x0, 0, 0]) cube([plate_w, plate_h, plate_t]);

    // контур грани
    translate([0, 0, plate_t - engrave])
        linear_extrude(engrave + 0.01)
            difference() {
                square([face_w, face_l]);
                offset(delta = -0.6) square([face_w, face_l]);
            }

    translate([shaft_x, shaft_y]) through(shaft_clear_d);

    if (peg_d > 0)
        translate([peg_x, peg_y, -0.01]) cylinder(d = peg_d + peg_clear, h = peg_h + 0.5);

    for (p = mount_pos)
        translate(p) {
            through(mount_d + bolt_clear);
            translate([0, 0, plate_t + 1 - nut_depth]) hex_pocket(nut_af, nut_depth + 1);
        }

    if (screw_head_d > 0)
        for (p = screw_pos)
            translate([p[0], p[1], -0.01]) cylinder(d = screw_head_d + 0.6, h = screw_head_h + 0.3);

    if (tab_hole_d > 0)
        translate([tab_hole_x, tab_hole_y]) through(tab_hole_d + bolt_clear);

    translate([face_w / 2, 2, 0]) engraved_text("MOTOR", 2.2);
    if (!measured)
        translate([face_w / 2 + 4, face_l - 4, 0]) engraved_text("DRAFT", 2.5);

    for (i = [0 : len(cal_d) - 1]) {
        x = face_w + margin + cal_w / 2;
        y = 4 + i * (plate_h - 12) / (len(cal_d) - 1);
        translate([x, y]) through(cal_d[i]);
        translate([x, y + cal_d[i] / 2 + 2]) engraved_text(cal_label[i], 2);
    }
}
