// --- 5-Bar Parallel Robot Visualization ---

/* [Geometry Configuration] */
// Distance between motor centers (U to V)
distance_uv = 100; // [50:1:300]

// Length of active cranks (UA, VB)
radius_r = 60;     // [10:1:200]

// Length of passive linkages (AC, BC)
length_l = 120;    // [10:1:300]

/* [Live Control] */
// Angle of Left Motor (U)
theta_a = 60;      // [-180:1:360]

// Angle of Right Motor (V)
theta_b = 120;     // [-180:1:360]

// Toggle Elbow Solution (1 = Up, -1 = Down)
solution_mode = 1; // [1, -1]


/* [Hidden] */
// The variables below here won't show in the customizer
// because of the [Hidden] tag above.

// --- FK Calculation Logic ---

// 1. Calculate Active Joint Positions (A and B)
// U is origin [0,0], V is at [distance_uv, 0]
Ax = radius_r * cos(theta_a);
Ay = radius_r * sin(theta_a);

Bx = distance_uv + radius_r * cos(theta_b);
By = radius_r * sin(theta_b);

// 2. Calculate Chord AB
dx = Bx - Ax;
dy = By - Ay;
dist_ab = sqrt(dx*dx + dy*dy);

// 3. Circle-Circle Intersection (Finding C)
// We check if the target is reachable.
// The distance between A and B must be less than combined link lengths.
// Since AC = BC = length_l, limit is 2*length_l.
valid = (dist_ab <= (2 * length_l));

// Since AC = BC, the triangle ABC is isosceles.
// The altitude from C lands exactly on the midpoint of AB.
a_to_p = dist_ab / 2;

// Height (h) from line AB to point C
h = sqrt(abs(length_l*length_l - a_to_p*a_to_p));

// Midpoint P coordinates
Px = Ax + 0.5 * (Bx - Ax);
Py = Ay + 0.5 * (By - Ay);

// C coordinates (adding the normal vector scaled by height h)
// Note: We use 0 as a fallback if invalid to prevent render errors
Cx = valid ? Px + solution_mode * h * (Ay - By) / dist_ab : 0;
Cy = valid ? Py + solution_mode * h * (Bx - Ax) / dist_ab : 0;


// --- Rendering ---
$fn=50; 

module joint(x, y, c) {
    color(c) translate([x, y, 0]) cylinder(h=5, r=4, center=true);
}

module link(x1, y1, x2, y2, c) {
    color(c) hull() {
        translate([x1, y1, 0]) cylinder(h=2, r=2, center=true);
        translate([x2, y2, 0]) cylinder(h=2, r=2, center=true);
    }
}

// Ground
color("gray") translate([-10, -2, -2]) cube([distance_uv+20, 4, 1]);
joint(0, 0, "red"); // U
joint(distance_uv, 0, "red"); // V

// Active Links
link(0, 0, Ax, Ay, "blue");
link(distance_uv, 0, Bx, By, "blue");
joint(Ax, Ay, "cyan"); // A
joint(Bx, By, "cyan"); // B

if (valid) {
    // Passive Links
    link(Ax, Ay, Cx, Cy, "green");
    link(Bx, By, Cx, Cy, "green");
    
    // End Effector
    translate([Cx, Cy, 5]) color("black") cylinder(h=15, r1=1, r2=3);
    joint(Cx, Cy, "orange");
    
    // Coordinates Text
    color("black") translate([Cx, Cy+10, 10]) 
        text(str("[", round(Cx), ", ", round(Cy), "]"), size=6, halign="center");
} else {
    // Visual Error Flag
    color("red") {
        translate([Px, Py, 0]) 
        text("BROKEN LINKAGE", size=10, halign="center");
        // Draw dashed lines to show where links want to go
        translate([Ax,Ay,0]) cylinder(h=1, r=length_l);
        translate([Bx,By,0]) cylinder(h=1, r=length_l);
    }
}