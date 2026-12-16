#!/usr/bin/env python3
"""
EN: Builds the PDF report of one simulation run from the data recorded by control_manager.py.
    Can also be used by hand:  python3 report_generator.py data/<run>_data.npy [fr|en]
FR: Construit le rapport PDF d'une simulation à partir des données de control_manager.py.
    Utilisable aussi à la main :  python3 report_generator.py data/<run>_data.npy [fr|en]
"""

import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.colors import ListedColormap

# EN: Names of the controller-internal columns, in the order published by control.py
# FR: Noms des colonnes internes du contrôleur, dans l'ordre publié par control.py
AXES = ['X', 'Y', 'Z', 'K', 'M', 'N']
LOG_COLUMNS = ([f'tau_{a}' for a in AXES] + [f'err_{a}' for a in AXES] + [f'tauD_{a}' for a in AXES])

BLUE, ORANGE, RED, GREY = '#1f6feb', '#e8710a', '#c0392b', '#6b7280'
LANG = 'fr'


def L(fr, en):
    return fr if LANG == 'fr' else en


def load(source):
    """EN: Returns (names, data[n, columns]) from the in-memory list or from a .npy file.
       FR: Renvoie (noms, données) depuis la liste en mémoire ou un fichier .npy."""
    arr = np.load(source, allow_pickle=True) if isinstance(source, str) else np.array(source, dtype=object)
    names = [str(n) for n in arr[0]]
    data = np.array(arr[1:], dtype=float)
    return names, data


def style():
    plt.rcParams.update({
        'font.size': 9, 'axes.titlesize': 10, 'axes.titleweight': 'bold', 'axes.labelsize': 9,
        'axes.grid': True, 'grid.color': '#e5e7eb', 'grid.linewidth': 0.6,
        'axes.spines.top': False, 'axes.spines.right': False,
        'legend.frameon': False, 'legend.fontsize': 8, 'figure.dpi': 100,
    })


def new_page(title):
    fig = plt.figure(figsize=(11.69, 8.27))
    fig.suptitle(title, fontsize=14, fontweight='bold', x=0.05, ha='left', y=0.975)
    return fig


def equal_3d(ax, pts):
    mid = (pts.max(0) + pts.min(0)) / 2
    half = max((pts.max(0) - pts.min(0)).max() / 2, 0.5)
    ax.set_xlim(mid[0] - half, mid[0] + half)
    ax.set_ylim(mid[1] - half, mid[1] + half)
    ax.set_zlim(mid[2] - half, mid[2] + half)
    ax.set_box_aspect((1, 1, 1))


def make_report(source, out_pdf, meta=None, language='fr'):
    global LANG
    LANG = language if language in ('fr', 'en') else 'fr'
    meta = meta or {}
    style()
    names, d = load(source)
    col = {n: i for i, n in enumerate(names)}
    n_thr = int(meta.get('nb_thrusters', 8))

    def c(name):
        return d[:, col[name]]

    t = c('t')
    t = t - t[0]
    pos = d[:, [col['x'], col['y'], col['z']]]
    pos_d = d[:, [col['x_d'], col['y_d'], col['z_d']]]
    vel = d[:, [col[k] for k in ('u', 'v', 'w', 'p', 'q', 'r')]]
    vel_d = d[:, [col[k] for k in ('u_d', 'v_d', 'w_d', 'p_d', 'q_d', 'r_d')]]
    u = d[:, [col[f'u{i+1}'] for i in range(n_thr)]]
    has_log = 'limit' in col and not np.all(np.isnan(c('limit')))
    if has_log:
        tau = d[:, [col[f'tau_{a}'] for a in AXES]]
        err = d[:, [col[f'err_{a}'] for a in AXES]]
        tau_done = d[:, [col[f'tauD_{a}'] for a in AXES]]
        u_raw = d[:, [col[f'uraw{i+1}'] for i in range(n_thr)]]
        limit = np.nanmedian(c('limit'))
    else:  # old file without internals / ancien fichier sans signaux internes
        tau = err = tau_done = np.full((len(t), 6), np.nan)
        u_raw = u.copy()
        limit = np.nanmax(np.abs(u))
    limit_t = c('limit') if has_log else np.full(len(t), limit)

    dist = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pos, axis=0), axis=1))])
    speed = np.linalg.norm(vel[:, :3], axis=1)
    speed_d = np.linalg.norm(vel_d[:, :3], axis=1)
    total = np.abs(u).sum(axis=1)
    capacity = n_thr * limit_t
    saturated = np.abs(u_raw) > limit_t[:, None] + 1e-3          # per thruster and sample
    any_sat = saturated.any(axis=1)
    dt = np.gradient(t) if len(t) > 1 else np.ones(1)
    pos_err = np.linalg.norm(pos - pos_d, axis=1)

    # EN: Scatter plots are thinned to ~2000 points: same look, much faster | FR: Nuages de points allégés
    thin = slice(None, None, max(1, len(t) // 2000))
    figs = []

    # ------------------------------------------------------------------ 1. Summary
    fig = new_page(L('Rapport de simulation', 'Simulation report'))
    ax = fig.add_axes([0.05, 0.08, 0.9, 0.82])
    ax.axis('off')
    lines_left = [
        (L('Trajectoire', 'Trajectory'), meta.get('trajectory', '?')),
        (L('Vitesse imposée', 'Set speed'), (f"{meta['speed']:g} m/s" if meta.get('speed', 0.0) > 0 else L('par défaut', 'default'))),
        (L('Limite par propulseur', 'Limit per thruster'), f'{limit:.1f} N'),
        (L('Nombre de propulseurs', 'Number of thrusters'), f'{n_thr}'),
        (L('Holonome', 'Holonomic'), L('oui', 'yes') if meta.get('holonomic', True) else L('non', 'no')),
        (L('Durée enregistrée', 'Recorded duration'), f'{t[-1]:.1f} s'),
        (L('Distance parcourue', 'Distance travelled'), f'{dist[-1]:.1f} m'),
    ]
    lines_right = [
        (L('Erreur de position RMS', 'Position error RMS'), f'{np.sqrt(np.nanmean(pos_err**2)):.3f} m'),
        (L('Erreur de position max', 'Position error max'), f'{np.nanmax(pos_err):.3f} m'),
        (L('Vitesse moyenne / max', 'Mean / max speed'), f'{speed.mean():.2f} / {speed.max():.2f} m/s'),
        (L('Poussée totale moyenne', 'Mean total thrust'), f'{total.mean():.1f} N ({100*total.mean()/capacity.mean():.0f} % ' + L('de la capacité', 'of capacity') + ')'),
        (L('Poussée max (un propulseur)', 'Peak thrust (one thruster)'), f'{np.abs(u).max():.1f} N'),
        (L('Temps en saturation', 'Time saturated'), f'{100*(dt*any_sat).sum()/dt.sum():.1f} %' if has_log else L('indisponible', 'n/a')),
        (L('Demande max / limite', 'Peak demand / limit'), f'{np.abs(u_raw).max()/limit:.2f}' if has_log else L('indisponible', 'n/a')),
    ]
    for lines, x in ((lines_left, 0.0), (lines_right, 0.52)):
        for k, (a, b) in enumerate(lines):
            ax.text(x, 0.92 - k * 0.075, a, fontsize=11, color=GREY, transform=ax.transAxes)
            ax.text(x + 0.24, 0.92 - k * 0.075, b, fontsize=11, fontweight='bold', transform=ax.transAxes)

    rms = np.sqrt(np.nanmean(err**2, axis=0)) if has_log else np.full(6, np.nan)
    ax.text(0, 0.36, L('Erreur RMS par axe (repère corps)', 'RMS error per axis (body frame)'), fontsize=11, fontweight='bold', transform=ax.transAxes)
    cell = [[f'{rms[i]:.3f}' if i < 3 else f'{np.degrees(rms[i]):.1f}' for i in range(6)]]
    tab = ax.table(cellText=cell, colLabels=[f'{a} ({"m" if i < 3 else "°"})' for i, a in enumerate(['xb', 'yb', 'zb', 'φ', 'θ', 'ψ'])],
                   bbox=[0.0, 0.17, 0.62, 0.15], cellLoc='center')
    tab.auto_set_font_size(False)
    tab.set_fontsize(10)
    for (r, _), cl in tab.get_celld().items():
        cl.set_edgecolor('#d1d5db')
        if r == 0:
            cl.set_facecolor('#f3f4f6')
    if has_log and any_sat.any():
        msg = L('Au moins un propulseur a saturé : la poussée demandée dépasse la limite.',
                'At least one thruster saturated: the demanded thrust exceeded the limit.')
        ax.text(0, 0.08, msg, fontsize=11, color=RED, transform=ax.transAxes)
    figs.append(fig)

    # ------------------------------------------------------------------ 2. Trajectories
    fig = new_page(L('Trajectoire désirée et trajectoire réalisée', 'Desired and actual trajectory'))
    ax3 = fig.add_axes([0.03, 0.06, 0.52, 0.84], projection='3d')
    ax3.plot(*pos_d.T, color=ORANGE, lw=1.6, ls='--', label=L('désirée', 'desired'))
    ax3.plot(*pos.T, color=BLUE, lw=1.8, label=L('réalisée', 'actual'))
    ax3.scatter(*pos[0], color='#16a34a', s=40, label=L('départ', 'start'), depthshade=False)
    ax3.scatter(*pos[-1], color=RED, s=40, label=L('fin', 'end'), depthshade=False)
    equal_3d(ax3, np.vstack([pos, pos_d]))
    ax3.set_xlabel('X0 (m)'); ax3.set_ylabel('Y0 (m)'); ax3.set_zlabel('Z0 (m)')
    ax3.legend(loc='upper left')
    axx = fig.add_axes([0.62, 0.52, 0.35, 0.38])
    axx.plot(pos_d[:, 0], pos_d[:, 1], color=ORANGE, ls='--', lw=1.4, label=L('désirée', 'desired'))
    axx.plot(pos[:, 0], pos[:, 1], color=BLUE, lw=1.6, label=L('réalisée', 'actual'))
    axx.set_aspect('equal', 'datalim')
    axx.set_xlabel('X0 (m)'); axx.set_ylabel('Y0 (m)')
    axx.set_title(L('Vue de dessus (X0-Y0)', 'Top view (X0-Y0)'))
    axz = fig.add_axes([0.62, 0.08, 0.35, 0.34])
    axz.plot(t, pos_d[:, 2], color=ORANGE, ls='--', lw=1.4)
    axz.plot(t, pos[:, 2], color=BLUE, lw=1.6)
    axz.set_xlabel('t (s)'); axz.set_ylabel('Z0 (m)')
    axz.set_title(L('Profondeur (Z0) en fonction du temps', 'Depth (Z0) over time'))
    figs.append(fig)

    # ------------------------------------------------------------------ 3. Speed
    fig = new_page(L('Vitesse du robot le long du parcours', 'Robot speed along the path'))
    gs = fig.add_gridspec(3, 3, left=0.06, right=0.97, bottom=0.07, top=0.91, hspace=0.5, wspace=0.3)
    a = fig.add_subplot(gs[0, :2])
    a.plot(t, speed_d, color=ORANGE, ls='--', lw=1.4, label=L('désirée', 'desired'))
    a.plot(t, speed, color=BLUE, lw=1.6, label=L('réalisée', 'actual'))
    a.set_xlabel('t (s)'); a.set_ylabel('|v| (m/s)'); a.legend()
    a.set_title(L('Vitesse linéaire en fonction du temps', 'Linear speed over time'))
    a = fig.add_subplot(gs[0, 2])
    a.plot(dist, speed, color=BLUE, lw=1.6)
    a.set_xlabel(L('distance parcourue (m)', 'distance travelled (m)')); a.set_ylabel('|v| (m/s)')
    a.set_title(L('Vitesse selon la position', 'Speed by position'))
    labels = ['ẋb', 'ẏb', 'żb', L('Vitesse de roulis (p)', 'Roll rate (p)'), L('Vitesse de tangage (q)', 'Pitch rate (q)'), L('Vitesse de lacet (r)', 'Yaw rate (r)')]
    units = ['m/s'] * 3 + ['rad/s'] * 3
    for k in range(6):
        a = fig.add_subplot(gs[1 + k // 3, k % 3])
        a.plot(t, vel_d[:, k], color=ORANGE, ls='--', lw=1.2)
        a.plot(t, vel[:, k], color=BLUE, lw=1.3)
        a.set_title(f'{labels[k]} ({units[k]})')
        a.set_xlabel('t (s)')
    figs.append(fig)

    # ------------------------------------------------------------------ 3b. Speed in the earth (world) frame
    # EN: Same page as above, but the velocities are along the fixed world axes (x east, y north, z up)
    #     instead of the robot's own axes, which turn with it.
    # FR: Même page que la précédente, mais les vitesses sont selon les axes fixes du monde (x est, y nord, z haut)
    #     et non selon les axes du robot, qui tournent avec lui.
    from scipy.spatial.transform import Rotation as Rot

    def to_world(angles, v):
        rot = Rot.from_euler('ZYX', np.column_stack([angles[:, 2], angles[:, 1], angles[:, 0]]))
        return np.hstack([rot.apply(v[:, :3]), rot.apply(v[:, 3:])])

    ang = d[:, [col['phi'], col['theta'], col['psi']]]
    ang_d = d[:, [col['phi_d'], col['theta_d'], col['psi_d']]]
    ok = ~(np.isnan(ang).any(axis=1) | np.isnan(ang_d).any(axis=1) | np.isnan(vel).any(axis=1) | np.isnan(vel_d).any(axis=1))
    vel_w = np.full_like(vel, np.nan)
    vel_dw = np.full_like(vel_d, np.nan)
    vel_w[ok] = to_world(ang[ok], vel[ok])
    vel_dw[ok] = to_world(ang_d[ok], vel_d[ok])

    fig = new_page(L('Vitesse du robot dans le repère terrestre (axes fixes X0, Y0, Z0)', 'Robot speed in the earth frame (fixed X0, Y0, Z0 axes)'))
    gs = fig.add_gridspec(3, 3, left=0.06, right=0.97, bottom=0.07, top=0.91, hspace=0.5, wspace=0.3)
    a = fig.add_subplot(gs[0, :2])
    a.plot(t, speed_d, color=ORANGE, ls='--', lw=1.4, label=L('désirée', 'desired'))
    a.plot(t, speed, color=BLUE, lw=1.6, label=L('réalisée', 'actual'))
    a.set_xlabel('t (s)'); a.set_ylabel('|v| (m/s)'); a.legend()
    a.set_title(L('Vitesse linéaire en fonction du temps (identique dans les deux repères)', 'Linear speed over time (same in both frames)'))
    a = fig.add_subplot(gs[0, 2])
    a.plot(dist, speed, color=BLUE, lw=1.6)
    a.set_xlabel(L('distance parcourue (m)', 'distance travelled (m)')); a.set_ylabel('|v| (m/s)')
    a.set_title(L('Vitesse selon la position', 'Speed by position'))
    labels_w = ['Ẋ0', 'Ẏ0', 'Ż0', r'$\Omega x_0$', r'$\Omega y_0$', r'$\Omega z_0$']
    for k in range(6):
        a = fig.add_subplot(gs[1 + k // 3, k % 3])
        a.plot(t, vel_dw[:, k], color=ORANGE, ls='--', lw=1.2)
        a.plot(t, vel_w[:, k], color=BLUE, lw=1.3)
        a.set_title(f'{labels_w[k]} ({units[k]})')
        a.set_xlabel('t (s)')
    figs.append(fig)

    # ------------------------------------------------------------------ 4. Total thrust
    fig = new_page(L('Poussée totale', 'Total thrust'))
    gs = fig.add_gridspec(2, 2, left=0.06, right=0.95, bottom=0.07, top=0.91, hspace=0.35, wspace=0.18)
    a = fig.add_subplot(gs[0, 0])
    a.plot(t, total, color=BLUE, lw=1.5, label=L('somme des |poussées|', 'sum of |thrusts|'))
    if has_log:
        a.plot(t, np.linalg.norm(tau_done[:, :3], axis=1), color=ORANGE, lw=1.3, label=L('force résultante |F|', 'net force |F|'))
    a.plot(t, capacity, color=RED, ls='--', lw=1.2, label=L('capacité maximale', 'maximum capacity'))
    a.set_xlabel('t (s)'); a.set_ylabel('N'); a.legend(loc='upper right')
    a.set_title(L('En fonction du temps', 'Over time'))
    a = fig.add_subplot(gs[1, 0])
    a.plot(dist, total, color=BLUE, lw=1.5)
    a.axhline(capacity.mean(), color=RED, ls='--', lw=1.2)
    a.set_xlabel(L('distance parcourue (m)', 'distance travelled (m)')); a.set_ylabel('N')
    a.set_title(L('En fonction de la position sur le parcours', 'By position along the path'))
    ax3 = fig.add_subplot(gs[:, 1], projection='3d')
    sc = ax3.scatter(*pos[thin].T, c=total[thin], cmap='viridis', s=8, depthshade=False, vmin=0, vmax=max(total.max(), 1e-6))
    equal_3d(ax3, pos)
    ax3.set_xlabel('X0 (m)'); ax3.set_ylabel('Y0 (m)'); ax3.set_zlabel('Z0 (m)')
    ax3.set_title(L('Poussée totale (N) sur la trajectoire 3D', 'Total thrust (N) on the 3D path'))
    fig.colorbar(sc, ax=ax3, shrink=0.55, pad=0.08, label='N')
    figs.append(fig)

    # ------------------------------------------------------------------ 5. Per-thruster over time
    fig = new_page(L('Poussée de chaque propulseur et limite de saturation', 'Thrust of each thruster and saturation limit'))
    gs = fig.add_gridspec(4, 2, left=0.06, right=0.97, bottom=0.07, top=0.91, hspace=0.55, wspace=0.12)
    for i in range(n_thr):
        a = fig.add_subplot(gs[i % 4, i // 4])
        if has_log:
            a.plot(t, u_raw[:, i], color=GREY, lw=0.9, ls=':', label=L('demande', 'demand'))
        a.plot(t, u[:, i], color=BLUE, lw=1.3, label=L('envoyée', 'sent'))
        a.axhline(limit, color=RED, ls='--', lw=1.0)
        a.axhline(-limit, color=RED, ls='--', lw=1.0, label=L('limite ±', 'limit ±') + f'{limit:.0f} N')
        if saturated[:, i].any():
            a.fill_between(t, -limit * 1.3, limit * 1.3, where=saturated[:, i], color=RED, alpha=0.12, lw=0)
        # EN: Show at most 3x the limit, so a huge demand does not flatten the rest | FR: Au plus 3x la limite
        top = min(max(limit, np.abs(u_raw[:, i]).max()), 3 * limit) * 1.15
        a.set_ylim(-top, top)
        a.set_title(L('Propulseur', 'Thruster') + f' {i+1}', loc='left')
        a.set_ylabel('N')
        if i % 4 == 3:
            a.set_xlabel('t (s)')
        if i == 0:
            a.legend(loc='upper right', ncol=3)
    figs.append(fig)

    # ------------------------------------------------------------------ 6. Per-thruster totals and position
    fig = new_page(L('Poussée de chaque propulseur : totaux et position', 'Thrust of each thruster: totals and position'))
    gs = fig.add_gridspec(3, 4, left=0.06, right=0.95, bottom=0.06, top=0.91, hspace=0.45, wspace=0.25, height_ratios=[1.1, 1, 1])
    idx = np.arange(1, n_thr + 1)
    a = fig.add_subplot(gs[0, :2])
    a.bar(idx, (np.abs(u) * dt[:, None]).sum(axis=0), color=BLUE, width=0.65)
    a.set_xticks(idx); a.set_xlabel(L('propulseur', 'thruster')); a.set_ylabel('N·s')
    a.set_title(L('Effort cumulé ∫|u|dt', 'Cumulated effort ∫|u|dt'))
    a = fig.add_subplot(gs[0, 2:])
    a.bar(idx, 100 * (saturated * dt[:, None]).sum(axis=0) / dt.sum(), color=RED, width=0.65)
    a.set_xticks(idx); a.set_xlabel(L('propulseur', 'thruster')); a.set_ylabel('%')
    a.set_title(L('Temps passé en saturation', 'Time spent saturated'))
    for i in range(n_thr):
        a = fig.add_subplot(gs[1 + i // 4, i % 4])
        sc = a.scatter(pos[thin, 0], pos[thin, 1], c=np.abs(u[thin, i]), cmap='viridis', s=5, vmin=0, vmax=max(limit, 1e-6))
        a.set_aspect('equal', 'datalim')
        a.set_title(L('Propulseur', 'Thruster') + f' {i+1}', loc='left')
        a.grid(False)
        a.tick_params(labelsize=7)
    cax = fig.add_axes([0.96, 0.08, 0.01, 0.4])
    fig.colorbar(sc, cax=cax, label=L('|poussée| (N), limite en haut', '|thrust| (N), limit at the top'))
    figs.append(fig)

    # ------------------------------------------------------------------ 7. Saturation map
    if has_log:
        fig = new_page(L('Saturation : demande / limite', 'Saturation: demand / limit'))
        a = fig.add_axes([0.08, 0.30, 0.82, 0.58])
        ratio = np.abs(u_raw) / limit_t[:, None]
        cmap = plt.get_cmap('viridis')
        im = a.imshow(ratio.T, aspect='auto', origin='lower', cmap=cmap, vmin=0, vmax=1.5,
                      extent=[t[0], t[-1], 0.5, n_thr + 0.5], interpolation='nearest')
        a.set_yticks(idx); a.set_ylabel(L('propulseur', 'thruster')); a.grid(False)
        fig.colorbar(im, ax=a, pad=0.01, label=L('|demande| / limite (> 1 : saturé)', '|demand| / limit (> 1: saturated)'))
        b = fig.add_axes([0.08, 0.07, 0.82, 0.14], sharex=a)
        b.fill_between(t, 0, any_sat.astype(float), step='mid', color=RED, alpha=0.6, lw=0)
        b.set_yticks([0, 1]); b.set_yticklabels(['', L('saturé', 'saturated')])
        b.set_xlabel('t (s)')
        b.set_title(L('Au moins un propulseur saturé', 'At least one thruster saturated'), loc='left')
        figs.append(fig)

    # ------------------------------------------------------------------ 8. Errors (earth frame R0)
    # EN: Position error along the fixed earth axes X0, Y0, Z0 (target minus robot) and orientation error as the
    #     rotation vector that takes the robot to the target orientation, about X0, Y0, Z0.
    # FR: Erreur de position selon les axes terrestres fixes X0, Y0, Z0 (cible moins robot) et erreur d'orientation
    #     sous forme du vecteur de rotation qui amène le robot à l'orientation visée, autour de X0, Y0, Z0.
    def euler_rot(a):
        return Rot.from_euler('ZYX', np.column_stack([a[:, 2], a[:, 1], a[:, 0]]))

    err_w = np.full((len(t), 6), np.nan)
    err_w[:, :3] = pos_d - pos
    err_w[ok, 3:] = (euler_rot(ang_d[ok]) * euler_rot(ang[ok]).inv()).as_rotvec()

    fig = new_page(L('Erreur de suivi sur les 6 axes (repère terrestre R0)', 'Tracking error on the 6 axes (earth frame R0)'))
    gs = fig.add_gridspec(2, 3, left=0.07, right=0.97, bottom=0.08, top=0.91, hspace=0.35, wspace=0.28)
    names_w = ['X0', 'Y0', 'Z0',
               L('Rotation autour de X0', 'Rotation about X0'), L('Rotation autour de Y0', 'Rotation about Y0'),
               L('Rotation autour de Z0', 'Rotation about Z0')]
    for k in range(6):
        a = fig.add_subplot(gs[k // 3, k % 3])
        y = err_w[:, k] if k < 3 else np.degrees(err_w[:, k])
        a.plot(t, y, color=BLUE, lw=1.3)
        a.axhline(0, color='black', lw=0.6)
        a.set_title(names_w[k], loc='left')
        a.set_ylabel('m' if k < 3 else '°')
        a.set_xlabel('t (s)')
    figs.append(fig)

    # ------------------------------------------------------------------ 9. Controller effort
    fig = new_page(L('Effort du contrôleur sur les 6 axes (repère corps)', 'Controller effort on the 6 axes (body frame)'))
    names_ax = [L('Cavalement X', 'Surge X'), L('Embardée Y', 'Sway Y'), L('Pilonnement Z', 'Heave Z'),
                L('Roulis K', 'Roll K'), L('Tangage M', 'Pitch M'), L('Lacet N', 'Yaw N')]
    gs = fig.add_gridspec(2, 3, left=0.07, right=0.97, bottom=0.10, top=0.91, hspace=0.35, wspace=0.28)
    for k in range(6):
        a = fig.add_subplot(gs[k // 3, k % 3])
        a.plot(t, tau[:, k], color=BLUE, lw=1.4, label=L('demandé (PID)', 'demanded (PID)'))
        a.plot(t, tau_done[:, k], color=ORANGE, lw=1.1, ls='--', label=L('fourni par les propulseurs', 'delivered by thrusters'))
        a.axhline(0, color='black', lw=0.6)
        a.set_title(names_ax[k], loc='left')
        a.set_ylabel('N' if k < 3 else 'N·m')
        a.set_xlabel('t (s)')
        if k == 0:
            a.legend(loc='upper right')
    fig.text(0.07, 0.02, L("L'écart entre les deux courbes apparaît quand les propulseurs saturent ou quand l'axe n'est pas commandé (modes 3 et 4 DDL).",
                           'A gap between the two curves appears when thrusters saturate or when an axis is not controlled (3 and 4 DOF modes).'),
             fontsize=8, color=GREY)
    figs.append(fig)

    with PdfPages(out_pdf) as pdf:
        for f in figs:
            pdf.savefig(f)
            plt.close(f)
    return out_pdf


if __name__ == '__main__':
    # python3 report_generator.py data.npy [fr|en] ['{"trajectory": "circle", ...}']
    import json
    src = sys.argv[1]
    lang = sys.argv[2] if len(sys.argv) > 2 else 'fr'
    meta = json.loads(sys.argv[3]) if len(sys.argv) > 3 else {}
    out = src.replace('.npy', '') + '_report.pdf'
    # EN: Write under a temporary name, so a half-written PDF never looks like a report
    # FR: Écriture sous un nom temporaire : un PDF incomplet ne ressemble jamais à un rapport
    make_report(src, out + '.tmp', meta, lang)
    import os
    os.replace(out + '.tmp', out)
    print(out)
