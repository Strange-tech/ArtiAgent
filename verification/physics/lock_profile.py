"""Section probes for integral pawls, without claiming an elastic solution.

A stator/wheel part label does not identify a deformable subvolume. Search
for a radial follower hypothesis in the measured tooth band. Report only
the hypothetical stroke to contact along that ray. The true contact point
may change during deflection; no binding to a material model is implied.
"""
import math

import numpy as np
import trimesh


def _rays(mesh, z, directions, inner=0.):
    segments = trimesh.intersections.mesh_plane(mesh, [0., 0., 1.], [0., 0., z])
    domain = np.full(len(directions), np.inf if inner else 0.)
    # Intersect each ray with the section polyline. Limit scratch arrays for
    # dense meshes. Radius either at the outer wall or first stator beyond it.
    for n in range(0, len(segments), 128):
        lines = segments[n:n+128, :, :2]
        p = lines[:, 0, :]
        delta = lines[:, 1, :] - p
        unit = directions[:, None, :]
        denom = unit[:, :, 0]*delta[:, 1] - unit[:, :, 1]*delta[:, 0]
        denom[np.abs(denom) < 1e-12] = np.nan
        t = (p[:, 0]*unit[:, :, 1] - p[:, 1]*unit[:, :, 0])/denom
        radius = (p[:, 0]*delta[:, 1] - p[:, 1]*delta[:, 0])/denom
        valid = (t >= -1e-9) & (t <= 1 + 1e-9) & (radius > inner)
        if inner:
            domain = np.minimum(domain, np.min(np.where(valid, radius, np.inf), axis=1))
        else:
            domain = np.maximum(domain, np.max(np.where(valid, radius, 0.), axis=1))
    return domain


def pawl_profile(wheel, frame, origin, axis, teeth):
    """Look for periodic relief over most azimuths, allowing a local stop."""
    if teeth > 128:
        return dict(status="unknown", reason="Section budget exceeded")
    x = np.cross(axis, np.eye(3)[np.argmin(np.abs(axis))])
    x /= np.linalg.norm(x)
    basis = np.column_stack((x, np.cross(axis, x), axis))

    def local(mesh):
        return trimesh.Trimesh((mesh.vertices-origin) @ basis, mesh.faces, process=False)

    rotor, support = local(wheel), local(frame)
    count = 64
    angles = np.arange(teeth*count) * (math.tau/(teeth*count))
    unit = np.column_stack((np.cos(angles), np.sin(angles)))
    zlo = max(rotor.bounds[0, 2], support.bounds[0, 2])
    zhi = min(rotor.bounds[1, 2], support.bounds[1, 2])
    if zhi <= zlo:
        return dict(status="unknown", reason="No axial overlap")
    winner = None
    for z in np.linspace(zlo, zhi, 13)[1:-1]:
        rad = _rays(rotor, z, unit)
        sectors = rad.reshape(teeth, count)
        shape = np.median(sectors, axis=0)
        depth = float(np.ptp(shape))
        if depth < 1e-5 or min(shape) <= 0:
            continue
        consistent = np.max(np.abs(sectors-shape), axis=1) < depth*.1
        if consistent.mean() < .75:
            continue
        fixed = _rays(support, z, unit, inner=float(np.min(shape)))
        # Only consider possible followers outside the tooth crests in
        # the released pose. Filter wide stop lands by their angular width.
        seen = (fixed > np.max(shape)) & (fixed < np.max(shape) + depth)
        for k in np.flatnonzero(seen & (fixed <= np.roll(fixed, 1)) &
                                (fixed <= np.roll(fixed, -1))):
            # A narrow follower has a distinct radial minimum. Wide
            # cylindrical stop lands often sit closer to the wheel.
            shoulders = fixed[(k + np.array([-1, 1])*count//4) % len(fixed)]
            if min(shoulders) - fixed[k] < .10*depth:
                continue
            score = consistent.mean()*depth/(fixed[k] - np.max(shape) + depth)
            if winner is None or score > winner[0]:
                winner = (score, z, k, fixed[k], rad)
    if winner is None:
        return dict(status="unknown", reason="No isolated radial follower near a periodic tooth band")
    _, z, k, radius, rad = winner
    phase = k - np.arange(count + 1)
    activation = radius-rad[phase]
    # An imposed radial stroke ignores compliance. Crossing the same pitch
    # backward reverses this trace. Keep the actual tooth asymmetry.
    v = origin + basis @ np.r_[radius*unit[k], z]
    return dict(status="conditional", candidate_contact_origin_mm=v.tolist(),
                inward_axis=(basis @ np.r_[-unit[k], 0.]).tolist(),
                angular_step_deg=360./teeth/count,
                radial_touch_mm=activation.tolist(),
                adjacent_station_touch_mm=[float(activation[0]), float(activation[-1])],
                first_crest_touch_mm=float(np.min(activation)),
                relief_mm=float(min(activation[0], activation[-1])-np.min(activation)),
                scope="Point follower at an inferred ray on the measured STL section. "
                      "No proof of identity, applied stroke, tip shape, tooth strength or elastic recovery.")

