"""Plant/pot collision cloud and height only; no centre or motion changes."""
import cv2
import numpy as np

REVISION = "plant-pot-height-35-65-v1"


def detected_pot_box(bgr, plant_mask, pot_hint=None):
    """Require a compact non-green body at the selected plant's base.

    A legacy anchor only constrains association; its rectangle is never
    accepted as a detection without measured RGB support.
    """
    h, w = plant_mask.shape
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    yy, xx = np.indices((h, w))
    px = np.nonzero(plant_mask)[1]
    if not len(px):
        return None
    left, right = max(0, px.min()-.05*w), min(w-1, px.max()+.05*w)
    centre = float(np.median(px))
    if pot_hint is not None and len(pot_hint) == 4:
        x, y, width, height = pot_hint
        left, right = max(0, x-.15*width), min(w-1, x+1.15*width)
        centre = x+.5*width
    eligible = (yy >= .65*h) & (xx >= left) & (xx <= right)
    green = (hsv[..., 0] >= 30) & (hsv[..., 0] <= 100) & (hsv[..., 1] >= 35)
    warm = ((hsv[..., 0] <= 28) | (hsv[..., 0] >= 170)) & (hsv[..., 1] >= 35)
    dark = (hsv[..., 2] <= 100) & ~green
    # Reject black background outside the plant: compact RGB components,
    # rather than the detector's rectangular default, must supply the body.
    body = ((warm | dark) & eligible).astype(np.uint8)
    warm = cv2.morphologyEx(body, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    count, labels, stats, centres = cv2.connectedComponentsWithStats(warm, 8)
    candidates = [i for i in range(1, count)
                  if stats[i, cv2.CC_STAT_AREA] >= max(50, int(.001*h*w))
                  and .08*w <= stats[i, cv2.CC_STAT_WIDTH] < min(.55*w, .95*(right-left))
                  and stats[i, cv2.CC_STAT_HEIGHT] <= int(np.ceil(.35*h))
                  and stats[i, cv2.CC_STAT_HEIGHT] >= .25*stats[i, cv2.CC_STAT_WIDTH]
                  and abs(centres[i, 0]-centre) <= .15*w]
    if not candidates:
        return None
    chosen = max(candidates, key=lambda i: stats[i, cv2.CC_STAT_AREA] /
                 (1 + abs(centres[i, 0] - centre) / max(1, w*.1)))
    x, y, width, height = [int(v) for v in stats[chosen, :4]]
    return [x, y, x+width, y+height]


def build_cloud(depth, plant_mask, service_mask, bgr, K, T, centre_xy, pot_hint=None):
    """Return the same cloud used for both collision and min/max Z height."""
    valid = np.isfinite(depth) & (depth > .10) & (depth < 4.)
    plant = np.asarray(plant_mask, bool) & valid
    if int(plant.sum()) < 100:
        raise RuntimeError("insufficient plant depth for height/collision cloud")
    pot_box = detected_pot_box(bgr, plant, pot_hint)
    pot = np.zeros(plant.shape, bool)
    if pot_box is not None:
        x0, y0, x1, y1 = pot_box
        pot[y0:y1, x0:x1] = True
        pot &= valid & (service_mask > 0)
        depths = depth[pot]
        if len(depths) >= 30:
            pot &= np.abs(depth - float(np.median(depths))) <= .10
        else:
            pot[:] = False
    has_pot = int(pot.sum()) >= 30
    if not has_pot:
        pot[:] = False
        pot_box = None
    yy, xx = np.nonzero(plant | pot)
    z = depth[yy, xx].astype(np.float64)
    camera = np.column_stack(((xx-K["cx"])*z/K["fx"],
                              (yy-K["cy"])*z/K["fy"], z))
    points = camera @ T[:3, :3].T + T[:3, 3]
    # Neighbour exclusion already happened in the final plant mask. This
    # modest XY gate rejects distant background; validated pot is independent.
    keep = (np.linalg.norm(points[:, :2] - np.asarray(centre_xy), axis=1) <= .48) | pot[yy, xx]
    points = points[keep]
    if len(points) < 100:
        raise RuntimeError("insufficient local plant/pot collision points")
    if len(points) > 120_000:
        # Keep both vertical endpoints so upload sampling cannot change H.
        indices = np.unique(np.r_[np.linspace(0, len(points)-1, 119_998, dtype=np.int64),
                                   np.argmin(points[:, 2]), np.argmax(points[:, 2])])
        points = points[indices]
    low, high = float(points[:, 2].min()), float(points[:, 2].max())
    if not np.isfinite([low, high]).all() or high <= low:
        raise RuntimeError("invalid plant/pot cloud height")
    report = dict(revision=REVISION, bottom_z_m=low, top_z_m=high,
                  total_height_m=high-low, has_pot=has_pot,
                  pot_detection="compact_non_green_base_RGB_and_valid_service_depth" if has_pot else "not_detected",
                  collision_pot_box_xyxy=pot_box, pot_depth_pixels=int(pot.sum()),
                  cloud_points=len(points), height_source="collision_cloud_min_max_base_z")
    return points.astype(np.float32), report
