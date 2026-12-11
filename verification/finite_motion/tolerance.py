"""Re-score a fixed numerical bracket without changing its witnesses or contract."""
import math
import numpy as np


def sensitivity(contract, lower, upper, levels=(1., 1.5, 2., 2.5, 3.), angle_deg=.25):
    if not math.isfinite(angle_deg) or not 0 < angle_deg < 180:
        raise ValueError("Need an angular scale in (0,180)")
    # Use distance to the frozen pivot: a tilt about a transverse axis can
    # move points far along the shaft too. This is a length scale, not an angle bound.
    points=np.asarray(contract["landmarks_mm"],float)-np.asarray(contract["origin_mm"],float)
    radius=float(np.linalg.norm(points,axis=1).max())
    scale=2*radius*math.sin(math.radians(angle_deg)/2)
    def classify(t):
        if not 0<t<math.inf:
            raise ValueError("Expected a positive finite tolerance")
        if any(x is not None and not 0<=x<math.inf for x in (lower,upper)):
            raise ValueError("Invalid evidence")
        if lower is not None and upper is not None and lower>upper:
            return "inconsistent"
        if lower is not None and lower>t:
            return "violation"
        if upper is not None and upper<=t:
            return "within_numerical_bound"
        return "unknown"
    return dict(radius_mm=radius,angle_scale_deg=angle_deg,scaled_mm=scale,
                scaled_status=classify(scale),fixed={str(t):classify(t) for t in levels},
                scope="Alternative landmark thresholds on the same bracket. The angular scale is illustrative. No independent angular, translation, retention or endpoint guarantee.")
