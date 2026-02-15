import numpy as np
import matplotlib.pyplot as plt

# --- Robot Parameters (Matches your OpenSCAD) ---
R = 40    # Active arm
dist_uv = 130 # (2 * R) + 10
L = 95 # 1.6 * R   # Passive arm
U = np.array([0, 0])      # Left Motor
V = np.array([dist_uv, 0]) # Right Motor
print(f"Robot Params: R={R:.1f}, L={L:.1f}, d={dist_uv:.1f}")

# Safety Limits (Transmission Angle in degrees)
MU_MIN = 20
MU_MAX = 160

def get_elbow_pos(motor_pos, end_effector, R, L, elbow_direction):
    """
    Finds the elbow position (A or B) given the motor and end-effector.
    This is effectively the Inverse Kinematics for one leg.
    Returns None if unreachable.
    """
    # Vector from Motor to Effector
    K = end_effector - motor_pos
    d = np.linalg.norm(K)

    # Cosine rule to find angle at Motor
    # d^2 + R^2 - 2*d*R*cos(theta) = L^2
    cos_angle = (d**2 + R**2 - L**2) / (2 * d * R)

    if abs(cos_angle) > 1.0:
        return None # Unreachable

    alpha = np.arccos(cos_angle)
    base_angle = np.arctan2(K[1], K[0])

    # Elbow angle relative to global frame
    # For "Elbow Up" configuration relative to the arm,
    # the logic depends on which leg and global config.
    # Standard geometric decomposition:
    theta = base_angle + elbow_direction * alpha

    elbow = motor_pos + np.array([R * np.cos(theta), R * np.sin(theta)])
    return elbow

def compute_safety_map():
    # Grid definition
    x_range = np.linspace(-100, 200, 300)
    y_range = np.linspace(-100, 250, 300)
    X, Y = np.meshgrid(x_range, y_range)

    # Initialize grid with NaN (unsafe)
    Safety = np.full(X.shape, np.nan)

    rows, cols = X.shape
    for r in range(rows):
        for c in range(cols):
            P_current = np.array([X[r,c], Y[r,c]])

            # --- Geometric Check 1: Reachable? ---
            dist_u = np.linalg.norm(P_current - U)
            dist_v = np.linalg.norm(P_current - V)

            # Quick fail if out of absolute bounds
            if (dist_u > R + L) or (dist_u < abs(L - R)): continue
            if (dist_v > R + L) or (dist_v < abs(L - R)): continue

            # --- Calculate Elbows (Inverse Kinematics) ---
            # For "Elbow Up" global config, the local math usually involves:
            # Left arm (U): Elbow bends "left/out" usually
            # Right arm (V): Elbow bends "right/out" usually
            # We assume the "elbows out" solution for a standard workspace
            A = get_elbow_pos(U, P_current, R, L, 1) # + alpha
            B = get_elbow_pos(V, P_current, R, L, -1) # - alpha

            if A is None or B is None:
                continue

            # --- Check Transmission Angle (mu) ---
            # Angle ACB
            vec_CA = A - P_current
            vec_CB = B - P_current

            # Dot product to find angle
            # dot = |a||b|cos(theta)
            # We know |a|=|b|=L
            dot_prod = np.dot(vec_CA, vec_CB)
            cos_mu = dot_prod / (L * L)

            # Clamp for float errors
            cos_mu = np.clip(cos_mu, -1.0, 1.0)
            mu = np.degrees(np.arccos(cos_mu))

            # --- Evaluate Safety ---
            if MU_MIN <= mu <= MU_MAX:
                # Store the value to plot a heatmap (closer to 90 is better)
                Safety[r,c] = mu

    return X, Y, Safety

# Plotting
X, Y, Safety = compute_safety_map()

plt.figure(figsize=(8, 8))
plt.title(f"Workspace Safety Map\n(Transmission Angle {MU_MIN}-{MU_MAX} deg)")
# Plot the heatmap
plt.pcolormesh(X, Y, Safety, cmap='RdYlGn', shading='auto')
plt.colorbar(label="Transmission Angle (Degrees)")

# Draw Motors
plt.plot(U[0], U[1], 'ro', markersize=10, label="Motor U")
plt.plot(V[0], V[1], 'bo', markersize=10, label="Motor V")
plt.legend()
plt.axis('equal')
plt.grid(True, alpha=0.3)
plt.xlabel("X (mm)")
plt.ylabel("Y (mm)")
plt.show()
