"""Eksperimen: panjang link L1 dan L2 tidak sama.

Memakai fungsi yang sama dengan ik_2d_path_tracing.ipynb, tetapi L1 dan L2
dijadikan parameter. Hasil gambar disimpan di outputs/eksperimen_link/.

Jalankan:  python eksperimen_link_beda.py
"""
import os

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.optimize import least_squares

OUT = os.path.join("outputs", "eksperimen_link")
os.makedirs(OUT, exist_ok=True)

# Lintasan sama persis dengan notebook
t = np.arange(0, 10 + 1e-9, 0.2)
center = np.array([0.3, 0.1])
radius = 0.15
theta = t * (2 * np.pi / t[-1])
points = center + radius * np.column_stack([np.cos(theta), np.sin(theta)])
dist = np.linalg.norm(points, axis=1)


def forward_kinematics(q, L1, L2):
    q1, q2 = q
    elbow = np.array([L1 * np.cos(q1), L1 * np.sin(q1)])
    tool = elbow + np.array([L2 * np.cos(q1 + q2), L2 * np.sin(q1 + q2)])
    return elbow, tool


def ik_analytic(x, y, L1, L2, elbow="down"):
    c2 = (x**2 + y**2 - L1**2 - L2**2) / (2 * L1 * L2)
    if abs(c2) > 1:
        raise ValueError(f"Titik ({x:.3f}, {y:.3f}) di luar jangkauan robot")
    sign = 1.0 if elbow == "down" else -1.0
    s2 = sign * np.sqrt(1 - c2**2)
    q2 = np.arctan2(s2, c2)
    q1 = np.arctan2(y, x) - np.arctan2(L2 * s2, L1 + L2 * c2)
    return np.array([q1, q2])


def ik_numeric(x, y, q_init, L1, L2):
    target = np.array([x, y])

    def residual(q):
        return forward_kinematics(q, L1, L2)[1] - target

    r = least_squares(residual, q_init, xtol=1e-12, ftol=1e-12, gtol=1e-12)
    return r.x, r.nfev


def wrap_to_pi(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def run(L1, L2):
    n = len(points)
    qa = np.full((n, 2), np.nan)
    qn = np.zeros((n, 2))
    nfev = np.zeros(n)
    q_init = np.array([0.0, 0.0])
    for i, (x, y) in enumerate(points):
        try:
            qa[i] = ik_analytic(x, y, L1, L2)
        except ValueError:
            pass
        qn[i], nfev[i] = ik_numeric(x, y, q_init, L1, L2)
        q_init = qn[i]
    err_n = np.array([np.linalg.norm(forward_kinematics(q, L1, L2)[1] - p) for q, p in zip(qn, points)])
    ok = ~np.isnan(qa[:, 0])
    err_a = np.array([np.linalg.norm(forward_kinematics(q, L1, L2)[1] - p) for q, p in zip(qa[ok], points[ok])])
    return qa, qn, nfev, err_a, err_n, ok


def report(name, L1, L2):
    qa, qn, nfev, err_a, err_n, ok = run(L1, L2)
    print(f"=== {name}: L1 = {L1}, L2 = {L2} ===")
    print(f"Workspace           : cincin {abs(L1 - L2):.2f} - {L1 + L2:.2f} m")
    print(f"Jarak titik ke base : {dist.min():.3f} - {dist.max():.3f} m")
    print(f"Titik terjangkau    : {ok.sum()} dari {len(points)}")
    if ok.any():
        print(f"Error analitik maks : {err_a.max():.2e} m")
    print(f"Error numerik maks  : {err_n.max():.2e} m (rata-rata {err_n.mean():.2e} m)")
    if ok.all():
        diff = np.abs(wrap_to_pi(qa - qn)).max()
        print(f"Beda sudut maks     : {diff:.2e} rad")
    step = np.degrees(np.abs(wrap_to_pi(np.diff(qn, axis=0))).max())
    print(f"Lompatan sudut maks : {step:.2f} deg (numerik)")
    print(f"q1 numerik          : {np.degrees(qn[:, 0]).min():.1f} s/d {np.degrees(qn[:, 0]).max():.1f} deg")
    print(f"q2 numerik          : {np.degrees(qn[:, 1]).min():.1f} s/d {np.degrees(qn[:, 1]).max():.1f} deg")
    print(f"nfev rata-rata      : {nfev.mean():.1f}")
    print(f"min |det J| = L1*L2*|sin q2| : {(L1 * L2 * np.abs(np.sin(qn[:, 1]))).min():.4f} m^2")
    if ok[0]:
        q1, q2 = qa[0]
        alpha = np.arctan2(points[0, 1], points[0, 0])
        beta = alpha - q1
        print(f"Titik pertama       : q1 = {np.degrees(q1):.2f}, q2 = {np.degrees(q2):.2f}, "
              f"beta = {np.degrees(beta):.2f}, q2/2 = {np.degrees(q2) / 2:.2f} deg")
    if not ok.all():
        bad = np.where(~ok)[0]
        print(f"Titik tak terjangkau: indeks {bad.min()}-{bad.max()}, t = {t[bad.min()]:.1f}-{t[bad.max()]:.1f} s")
        print(f"Error numerik di titik itu: maks {err_n[bad].max() * 1000:.1f} mm")
        print(f"Error numerik di titik terjangkau: maks {err_n[ok].max():.2e} m")
    print()
    return qa, qn, ok, err_n


base = report("Acuan", 0.3, 0.3)
caseA = report("Kasus A", 0.35, 0.25)
caseB = report("Kasus B", 0.4, 0.2)


def ring(ax, L1, L2, color):
    ang = np.linspace(0, 2 * np.pi, 400)
    for r, ls in [(L1 + L2, "-"), (abs(L1 - L2), "--")]:
        if r > 0:
            ax.plot(r * np.cos(ang), r * np.sin(ang), ls, color=color, lw=1.5)


def draw_arm(ax, q, L1, L2, color, label=None):
    e, tl = forward_kinematics(q, L1, L2)
    ax.plot([0, e[0], tl[0]], [0, e[1], tl[1]], "-o", color=color, lw=4, ms=7, label=label)


# Gambar 1: workspace dan lintasan untuk kedua kasus
fig, axes = plt.subplots(1, 2, figsize=(11, 5.2))
for ax, (title, L1, L2, res) in zip(axes, [("Kasus A: L1 = 0.35, L2 = 0.25", 0.35, 0.25, caseA),
                                           ("Kasus B: L1 = 0.40, L2 = 0.20", 0.40, 0.20, caseB)]):
    qa, qn, ok, err_n = res
    ang = np.linspace(0, 2 * np.pi, 400)
    inner = abs(L1 - L2)
    ax.fill(inner * np.cos(ang), inner * np.sin(ang), color="tab:red", alpha=0.12,
            label=f"tak terjangkau (r < {inner:.2f} m)")
    ring(ax, L1, L2, "0.5")
    ax.plot(points[:, 0], points[:, 1], "k-", lw=1.5, label="lintasan target")
    ax.plot(points[ok, 0], points[ok, 1], "o", color="tab:blue", ms=5, label="titik terjangkau")
    if (~ok).any():
        ax.plot(points[~ok, 0], points[~ok, 1], "x", color="tab:red", ms=9, mew=2, label="titik tak terjangkau")
    draw_arm(ax, qn[27], L1, L2, "tab:orange", label=f"lengan, IK numerik (t = {t[27]:.1f} s)")
    ax.plot(0, 0, "ks", ms=10)
    ax.set_xlim(-0.65, 0.65)
    ax.set_ylim(-0.4, 0.5)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.4)
    ax.set_title(title)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.legend(loc="lower left", fontsize=8)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "workspace.png"), dpi=150, bbox_inches="tight")
plt.close(fig)

# Gambar 2: sudut sendi kasus A dibanding acuan L1 = L2
fig, ax = plt.subplots(figsize=(7, 4.2))
ax.plot(t, np.degrees(base[0][:, 0]), "--", color="tab:blue", lw=1.5, label="q1 (L1 = L2 = 0.3)")
ax.plot(t, np.degrees(base[0][:, 1]), "--", color="tab:orange", lw=1.5, label="q2 (L1 = L2 = 0.3)")
ax.plot(t, np.degrees(caseA[0][:, 0]), "-", color="tab:blue", lw=2.5, label="q1 (Kasus A)")
ax.plot(t, np.degrees(caseA[0][:, 1]), "-", color="tab:orange", lw=2.5, label="q2 (Kasus A)")
ax.set_xlabel("waktu [s]")
ax.set_ylabel("sudut [derajat]")
ax.set_title("Sudut sendi: L1 = L2 vs Kasus A (0.35 / 0.25)")
ax.grid(True, alpha=0.4)
ax.legend(fontsize=8, loc="center right")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "joint_angles_A.png"), dpi=150, bbox_inches="tight")
plt.close(fig)

# Gambar 3: error numerik kasus B per titik
qa, qn, ok, err_n = caseB
fig, ax = plt.subplots(figsize=(7, 4.2))
ax.plot(t, err_n * 1000, "-o", color="tab:red", ms=4)
ax.axhline(0, color="0.5", lw=1)
ax.set_xlabel("waktu [s]")
ax.set_ylabel("error posisi numerik [mm]")
ax.set_title("Kasus B: error IK numerik di setiap titik")
ax.grid(True, alpha=0.4)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "error_B.png"), dpi=150, bbox_inches="tight")
plt.close(fig)
print("Gambar disimpan di", OUT)
