import numpy as np
import matplotlib.pyplot as plt

# --- CONFIGURATION (Tune these!) ---
R = 50    # Active arm
dist_uv = (2 * R) + 10
L = 1.9 * R   # Passive arm
servo_res = 0.2   # Servo resolution in degrees

# --- CALCULATIONS ---
U = np.array([-dist_uv/2, 0])
V = np.array([dist_uv/2, 0])

def get_resolution_error(P):
    """
    Calculates the worst-case step size (mm) at point P
    for a given servo angular step.
    This approximates the Jacobian relationship.
    """
    # Inverse Kinematics to find Elbows
    def solve_elbow(Motor, P, hand):
        d_vec = P - Motor
        d = np.linalg.norm(d_vec)
        if d > (R + L) or d < abs(L - R): return None

        alpha = np.arccos((d**2 + R**2 - L**2) / (2 * d * R))
        base_angle = np.arctan2(d_vec[1], d_vec[0])
        theta = base_angle + hand * alpha
        elbow = Motor + R * np.array([np.cos(theta), np.sin(theta)])
        return elbow

    # 1. Find Elbows A and B
    A = solve_elbow(U, P, 1)  # Left elbow up
    B = solve_elbow(V, P, -1) # Right elbow up (symmetric)
    if A is None or B is None: return np.nan

    # 2. Jacobian Approximation (Geometric)
    # The 'velocity' at C is perpendicular to AC and BC.
    # We perturb thetaA and thetaB by servo_res and see how much C moves.

    # Simple perturbation method (Robust & easy to understand)
    # Move arm A by small delta
    theta_A_curr = np.arctan2(A[1]-U[1], A[0]-U[0])
    A_new = U + R * np.array([np.cos(theta_A_curr + np.radians(servo_res)),
                              np.sin(theta_A_curr + np.radians(servo_res))])

    # Recalculate C (Intersection of Circle(A_new, L) and Circle(B, L))
    # This is the motion if ONLY motor A moves.
    # Repeat for Motor B.
    # The worst case step is the max of these two motions.

    # Intersection logic for perturbation
    d_AB = np.linalg.norm(B - A_new)
    if d_AB > 2*L: return np.nan # Singularity

    h = np.sqrt(L**2 - (d_AB/2)**2)
    P2 = A_new + 0.5 * (B - A_new)

    # Standard 5-bar FK solution for C
    # Note: We need to maintain the same "solution mode" (up/down)
    # This is simplified for the scalar magnitude check
    perp = np.array([-(B[1]-A_new[1]), (B[0]-A_new[0])]) / d_AB
    C_new = P2 + h * perp # Assuming one solution for perturbation magnitude

    step_error = np.linalg.norm(C_new - P)
    return step_error

# --- PLOTTING ---
x_range = np.linspace(-150, 150, 100)
y_range = np.linspace(-50, 250, 100)
X, Y = np.meshgrid(x_range, y_range)
ResMap = np.zeros_like(X)

for r in range(X.shape[0]):
    for c in range(X.shape[1]):
        P = np.array([X[r,c], Y[r,c]])
        err = get_resolution_error(P)
        ResMap[r,c] = err

plt.figure(figsize=(9, 8))
# Filter out unreachable (NaN)
ResMap_masked = np.ma.masked_invalid(ResMap)

# Plot Heatmap
# We want LOW error (Blue) to be good, HIGH error (Red) to be bad.
plt.pcolormesh(X, Y, ResMap_masked, cmap='jet', shading='auto', vmin=0, vmax=1.0)
plt.colorbar(label=f"Pen Step Size (mm) per {servo_res}° Input")

# Draw Setup
plt.plot(U[0], U[1], 'ko', markersize=10, label="Motor U")
plt.plot(V[0], V[1], 'ko', markersize=10, label="Motor V")
plt.title(f"Resolution Distortion Map\nd={dist_uv}, R={R}, L={L}")
plt.xlabel("X (mm)")
plt.ylabel("Y (mm)")
plt.axis('equal')
plt.grid(True, alpha=0.3)
plt.show()