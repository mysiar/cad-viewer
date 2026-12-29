// A rook (chess piece) that uses the main features of the language.
height = 40;
radius = 10;
notches = 4;
$fn = 48;

function ring(r, h) = [[0, 0], [r, 0], [r, h], [0, h]];

module repeat(count) {
    for (i = [0 : count - 1])
        rotate(i * 360 / count) children();
}

module base() {
    rotate_extrude() polygon(ring(radius, 4));
    translate([0, 0, 4]) cylinder(h = 4, r1 = radius, r2 = radius * 0.7);
}

module body() {
    hull() {
        translate([0, 0, 8]) linear_extrude(1) circle(radius * 0.7);
        translate([0, 0, height - 13]) linear_extrude(1) circle(radius * 0.5);
    }
}

module crown() {
    translate([0, 0, height - 12]) difference() {
        cylinder(h = 12, r = radius * 0.8);
        translate([0, 0, 6]) cylinder(h = 7, r = radius * 0.5);
        repeat(notches) translate([0, -1.5, 8]) cube([radius, 3, 5]);
    }
}

union() {
    base();
    body();
    crown();
}
