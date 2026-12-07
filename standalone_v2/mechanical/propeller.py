"""One-piece, direction-reversible prototype propeller and numerical load screening, dimensions in mm."""

from math import pi

import manifold3d as m
import numpy as np
import trimesh

# Each row is radial x, chord, full thickness (mm) and pitch angle (degrees).
# Sections are centrally symmetric ellipses. Either chord end can lead.
STATIONS = np.array(
    [
        [8, 19, 5.5, 0],
        [12, 24, 6.0, 3],
        [18, 28, 6.8, 16],
        [26, 32, 6.6, 26],
        [36, 33, 6.0, 25.5],
        [50, 33, 5.4, 21.5],
        [68, 31, 4.6, 16.5],
        [88, 27, 3.7, 12.9],
        [105, 23, 3.0, 10.8],
        [115, 18, 2.6, 9.9],
        [122, 11, 1.9, 9.4],
        [125, 2.2, 1.4, 9.1],
    ],
    dtype=float,
)
HUB_OD, HUB_THICK, PILOT_BORE = 31, 6.8, 8.25
DRIVE_PITCH_DIAMETER, DRIVE_HOLE = 18, 4.25
TRIAL_DENSITY = 1.09  # g/cm3, replace with actual finished mass and filament density.


def mesh(solid):
    data = solid.to_mesh()
    return trimesh.Trimesh(
        vertices=data.vert_properties[:, :3], faces=data.tri_verts, process=True
    )


def disk(r, bottom, h):
    return m.Manifold.cylinder(h, r, circular_segments=96).translate([0, 0, bottom])


def propeller(hand):
    """CW/CCW is the positive-thrust spin, looking toward the hub from the shaft tip."""
    if hand not in ("CW", "CCW"):
        raise ValueError("hand must be CW or CCW")
    if hand == "CCW":
        return propeller("CW").mirror((0, 1, 0))
    radial = np.unique(np.r_[STATIONS[:, 0], np.arange(8.5, 125, 1)])
    chord, thick, pitch = (
        np.interp(radial, STATIONS[:, 0], STATIONS[:, i]) for i in (1, 2, 3)
    )
    angle = -np.deg2rad(pitch)
    n = 48
    theta = np.arange(n) * 2 * pi / n
    offset = 0.5 * chord[:, None] * np.cos(theta)
    height = 0.5 * thick[:, None] * np.sin(theta)
    co, si = np.cos(angle)[:, None], np.sin(angle)[:, None]
    ring = np.stack(
        (
            np.broadcast_to(radial[:, None], offset.shape),
            offset * co - height * si,
            offset * si + height * co,
        ),
        axis=2,
    )
    faces = []
    for j in range(len(radial) - 1):
        for i in range(n):
            a, b = n * j + i, n * j + (i + 1) % n
            faces.extend([[a, b, b + n], [a, b + n, a + n]])
    for i in range(1, n - 1):
        faces.append([0, i + 1, i])
        a = (len(radial) - 1) * n
        faces.append([a, a + i, a + i + 1])
    blade = m.Manifold(
        m.Mesh(
            np.ascontiguousarray(ring.reshape(-1, 3), dtype=np.float32),
            np.ascontiguousarray(faces, dtype=np.uint32),
        )
    )
    assert blade.volume() > 0
    h = HUB_THICK / 2
    solid = disk(HUB_OD / 2, -h, 2 * h) + blade + blade.rotate([0, 0, 180])
    solid -= disk(PILOT_BORE / 2, -h - 9, HUB_THICK + 18)
    for y in (-DRIVE_PITCH_DIAMETER / 2, DRIVE_PITCH_DIAMETER / 2):
        solid -= disk(DRIVE_HOLE / 2, -h - 9, HUB_THICK + 18).translate([0, y, 0])
    return solid


def screening(solid, density=TRIAL_DENSITY):
    """Exact mesh mass properties, ideal momentum floor, and centrifugal load outside x=18 mm."""
    prop = mesh(solid)
    radial = np.linalg.norm(prop.vertices[:, :2], axis=1)
    cut = m.Manifold.cube([150, 100, 60]).translate([18, -50, -30])
    outer = mesh(solid ^ cut)
    mass_kg = outer.volume * density / 1e6
    radius_m = radial.max() / 1000
    inertia = prop.moment_inertia[2, 2] * density / 1e12  # mm^5 g/cm^3 -> kg m^2
    root_area_mm2 = pi * 28 * 6.8 / 4  # full ellipse at x=18 mm
    values = {}
    for rpm in (3000, 6000, 9000):
        omega = rpm * 2 * pi / 60
        axial_force = mass_kg * omega**2 * outer.center_mass[0] / 1000
        values[str(rpm)] = dict(
            tip_speed_m_s=round(omega * radius_m, 1),
            centrifugal_N_per_blade_at_x18=round(axial_force, 1),
            nominal_membrane_MPa=round(axial_force / root_area_mm2, 2),
            rotor_kinetic_energy_J=round(0.5 * inertia * omega**2, 2),
        )
    # Triangle centre ± maximum vertex distance bounds the radial reach of an
    # entire planar triangle, including ones crossing the radial band cut.
    xy = prop.triangles[:, :, :2]
    centres = xy.mean(axis=1)
    lower = np.linalg.norm(centres, axis=1) - np.linalg.norm(
        xy - centres[:, None, :], axis=2
    ).max(axis=1)
    upper = np.linalg.norm(xy, axis=2).max(axis=1)
    absz = np.abs(prop.triangles[:, :, 2]).max(axis=1)
    zones = [
        [13.1, 9.4]
    ]  # positive screw heads and rear metal flange share this small-radius envelope
    for lo, hi in ((0, 40), (40, 65), (65, 90), (90, 110), (110, 125.1)):
        height = absz[(lower < hi) & (upper > lo)].max()
        zones.append([hi, float(np.ceil(height * 10) / 10)])
    return dict(
        swept_zones_radius_half_height_mm=zones,
        diameter_mm=round(2 * radius_m * 1000, 3),
        axial_half_envelope_mm=round(float(abs(prop.vertices[:, 2]).max()), 3),
        nominal_volume_cm3=round(prop.volume / 1000, 3),
        density_g_cm3_assumed=density,
        solid_mass_g=round(prop.volume * density / 1000, 2),
        cg_norm_mm=float(np.linalg.norm(prop.center_mass)),
        Izz_kg_m2=round(inertia, 9),
        outboard_mass_g_per_blade_at_x18=round(mass_kg * 1000, 2),
        outboard_centroid_x_mm=round(outer.center_mass[0], 2),
        root_section_at_x18_mm2=round(root_area_mm2, 2),
        load_examples_not_operating_limits=values,
    )


def static_aero(rpm, lift_slope, zero_lift_drag, density_air=1.225):
    """Illustrative annular blade-element/momentum calculation, uniform air and no swirl.

    Polar data for printed double-ended sections have to be measured. The two
    supplied scenarios are sensitivity probes rather than fitted predictions.
    """
    omega = rpm * 2 * pi / 60
    radius = 0.125
    edges = np.linspace(0.018, radius, 221)
    stations = (edges[:-1] + edges[1:]) / 2
    chord = np.interp(stations * 1000, STATIONS[:, 0], STATIONS[:, 1]) / 1000
    beta = np.deg2rad(np.interp(stations * 1000, STATIONS[:, 0], STATIONS[:, 3]))
    tangential = omega * stations

    def loads(induced):
        phi = np.arctan2(induced, tangential)
        cl = np.clip(lift_slope * (beta - phi), -1.0, 1.0)
        cd = zero_lift_drag + 0.10 * cl**2
        pressure_times_blades = density_air * (tangential**2 + induced**2) * chord
        normal = pressure_times_blades * (cl * np.cos(phi) - cd * np.sin(phi))
        tangency = pressure_times_blades * (cl * np.sin(phi) + cd * np.cos(phi))
        tip_loss = (
            2
            / pi
            * np.arccos(
                np.exp(
                    -(radius - stations) / (stations * np.maximum(0.001, np.sin(phi)))
                )
            )
        )
        momentum = 4 * pi * density_air * stations * induced**2 * tip_loss
        return normal - momentum, normal, tangency * stations

    low, high = np.zeros_like(stations), tangential * np.tan(beta)
    for _ in range(42):
        trial = (low + high) / 2
        need_more = loads(trial)[0] > 0
        low, high = np.where(need_more, trial, low), np.where(need_more, high, trial)
    residual, load, torque = loads((low + high) / 2)
    assert np.max(np.abs(residual)) < 1e-6
    thrust, shaft_q = (float(np.sum(x * np.diff(edges))) for x in (load, torque))
    return {
        "rpm": rpm,
        "T_N": round(thrust, 3),
        "Q_Nm": round(shaft_q, 4),
        "shaft_power_W": round(shaft_q * omega, 1),
    }


def fit_articles(out):
    """Write a stationary hub gauge and the 2D cut profile for its metal capture cap."""
    half = HUB_THICK / 2
    gauge = disk(HUB_OD / 2, -half, HUB_THICK) - disk(
        PILOT_BORE / 2, -half - 1, HUB_THICK + 2
    )
    for y in (-DRIVE_PITCH_DIAMETER / 2, DRIVE_PITCH_DIAMETER / 2):
        gauge -= disk(DRIVE_HOLE / 2, -half - 1, HUB_THICK + 2).translate([0, y, 0])
    p = mesh(gauge)
    p.apply_translation([0, 0, half])
    p.export(out / "stationary_hub_gauge.stl")
    verify = trimesh.load_mesh(out / "stationary_hub_gauge.stl")
    assert verify.is_volume and verify.body_count == 1
    dxf = [
        "0",
        "SECTION",
        "2",
        "HEADER",
        "9",
        "$ACADVER",
        "1",
        "AC1015",
        "9",
        "$INSUNITS",
        "70",
        "4",
        "0",
        "ENDSEC",
        "0",
        "SECTION",
        "2",
        "ENTITIES",
    ]
    for y, diameter in ((0, 26), (0, 8.5), (-9, 4.25), (9, 4.25)):
        dxf.extend(
            [
                "0",
                "CIRCLE",
                "8",
                "CUT",
                "10",
                "0",
                "20",
                str(y),
                "30",
                "0",
                "40",
                str(diameter / 2),
            ]
        )
    dxf.extend(["0", "ENDSEC", "0", "EOF"])
    (out / "metal_drive_cap_3mm.dxf").write_text("\n".join(dxf) + "\n")


def interface_view(out):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle

    fig, (plan, section) = plt.subplots(
        1,
        2,
        figsize=(12, 5),
        layout="constrained",
        gridspec_kw={"width_ratios": [0.9, 1.25]},
    )
    ink = "#243c49"
    al = "#a1b2b8"
    poly = "#eeb78e"
    steel = "#476b78"
    fig.suptitle(
        "Printed hub and removable metal drive  ·  fit article",
        weight="bold",
        fontsize=15,
    )
    plan.set_title("Front face  ·  nominal millimetres")
    for radius, color, style in [
        (15.5, poly, "-"),
        (13, al, "-"),
        (9, "none", "--"),
        (4.25, "white", "-"),
    ]:
        plan.add_patch(
            Circle((0, 0), radius, facecolor=color, edgecolor=ink, lw=1.1, ls=style)
        )
    for s in (-1, 1):
        plan.add_patch(Circle((0, 9 * s), 2.125, facecolor="white", edgecolor=ink))
    plan.axvline(0, color=ink, lw=0.4, ls=":")
    plan.axhline(0, color=ink, lw=0.4, ls=":")

    def label(ax, xy, txt, where):
        ax.annotate(
            txt,
            xy=xy,
            xytext=where,
            fontsize=8.4,
            ha="left",
            va="center",
            color=ink,
            arrowprops=dict(arrowstyle="-", lw=0.8, color=ink, shrinkA=2, shrinkB=2),
        )

    label(plan, (-7.2, 13.4), "Ø31 printed hub", (-24, 19))
    label(plan, (7.3, 10), "Ø26 metal cap", (8, 17))
    label(plan, (0, -9), "2 × Ø4.25 through\non Ø18 pitch circle", (-24, -20))
    label(plan, (3.1, 2.8), "Ø8.50 cap bore\nØ8.25 printed bore", (10, -18))
    plan.set(xlim=(-25, 27), ylim=(-25, 24), aspect="equal")
    plan.axis("off")
    section.set_title("Axial section  ·  through both shoulder screws")

    def rect(x, y, w, h, color):
        section.add_patch(
            Rectangle((x, y), w, h, facecolor=color, edgecolor=ink, lw=0.7)
        )

    # x is radial, y is measured from the printed propeller midplane.
    rect(-13.85, -18, 27.7, 6, "#c8d0d3")
    rect(-13, -9.4, 26, 6, al)
    rect(-3.99, -3.4, 7.98, 6.5, al)
    for s in (-1, 1):
        rect(-15.5 if s < 0 else 4.125, -3.4, 11.375, 6.8, poly)
        rect(-13 if s < 0 else 4.25, 3.4, 8.75, 3, al)
        rect(s * 9 - 2, -3.6, 4, 10, steel)
        rect(s * 9 - 3.5, 6.4, 7, 3, steel)
        rect(s * 9 - 1.5, -10.6, 3, 7, steel)
    section.axhline(0, color=ink, lw=0.45, ls=":")
    label(section, (-11.5, 8), "Ø4 × 10 shoulder, M3 thread", (-29, 15))
    label(section, (11.6, 4.7), "3.00 cap", (16.5, 9))
    label(section, (14.4, 1.2), "6.80 printed hub", (16.5, 3))
    label(section, (3.6, 1), "Ø7.98 metal pilot", (15.8, -3))
    label(section, (11, -7), "6.00 rear flange", (16.5, -9))
    label(
        section, (0, -10.6), "Inspect sample for a positive bell-side drive", (-25, -24)
    )
    section.text(0, -15.5, "AIR2216 front", ha="center", va="center", fontsize=8.5)
    section.set(xlim=(-30, 41), ylim=(-27, 20), aspect="equal")
    section.axis("off")
    fig.text(
        0.5,
        0.012,
        "Rotor mounting face to printed midplane 44.00 mm assumed  ·  Metal drive and clamp stack require sample fitting, balance and proof tests",
        ha="center",
        fontsize=8.5,
        color=ink,
    )
    fig.savefig(out / "propeller_interface.png", dpi=165, facecolor="white")
    plt.close(fig)
