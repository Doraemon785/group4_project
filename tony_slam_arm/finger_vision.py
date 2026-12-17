"""Register each URDF finger silhouette to observed RGB-D edges at image time."""
import math
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from tony_slam_traffic.footprint import origin

FINGER_LINKS = ('px100/left_finger_link', 'px100/right_finger_link')


def jaw_station(observation, offset):
    """Centre between the two measured finger frames at the desired insertion depth."""
    roots = np.array([np.asarray(finger['transform'])[:3, 3] for finger in observation['fingers']])
    midpoint = roots.mean(axis=0)
    axis = np.asarray(observation['tcp_axis'])
    length = (np.asarray(observation['tcp_origin']) - midpoint) @ axis + offset
    jaw = midpoint + length * axis
    if observation.get('finger_source') == 'rgbd':
        side = np.cross([0., 0., 1.], axis)
        side /= np.linalg.norm(side)
        left, right = [np.asarray(finger['points']) @ side for finger in observation['fingers']]
        jaw += ((left.min() + right.max()) / 2 - jaw @ side) * side
    return jaw


def jaw_target_angles(observation, offset):
    """Signed bearing at the jaws and equivalent turn around the chassis centre."""
    axis = np.asarray(observation['tcp_axis'], dtype=float)[:2]
    norm = np.linalg.norm(axis)
    if not np.isfinite(norm) or norm < 1.e-9:
        raise ValueError('No horizontal gripper axis')
    axis = axis / norm
    side = np.array([-axis[1], axis[0]])
    jaw = jaw_station(observation, offset)[:2]
    target = np.asarray(observation['center'], dtype=float)[:2]
    if not np.isfinite([jaw, target]).all():
        raise ValueError('Invalid gripper or workpiece position')
    forward = float((target - jaw) @ axis)
    lateral = float((target - jaw) @ side)
    if forward <= 0.:
        # At or past the grasp plane, the bearing is singular. Never turn back.
        return 0., 0.
    bearing = math.atan2(lateral, forward)
    # A base turn rotates the jaws too. Solve side·R(-turn)·target = side·jaw
    # on the forward branch so a short remaining gap cannot amplify a tiny offset.
    radius = np.linalg.norm(target)
    if radius <= 0. or target @ axis <= 0. or abs(jaw @ side) > radius:
        raise ValueError('Target outside forward steering geometry')
    turn = math.atan2(target @ side, target @ axis) - math.asin((jaw @ side) / radius)
    return bearing, turn


def finger_surfaces(share):
    """Sample the actual visual meshes, in each finger frame, once at startup."""
    robot = ET.parse(share / 'urdf/robot.urdf')
    surfaces = []
    for link in FINGER_LINKS:
        visual = robot.find(f"link[@name='{link}']/visual")
        mesh = visual.find('geometry/mesh')
        file = share / mesh.get('filename').removeprefix('package://tony_slam/')
        dtype = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('attr', '<u2')])
        triangles = np.frombuffer(file.read_bytes(), dtype=dtype, offset=84)['v']
        triangles = triangles * np.fromstring(mesh.get('scale'), sep=' ')
        frame = origin(visual.find('origin'))
        points = []
        for a, b, c in triangles:
            n = max(1, int(np.ceil(max(np.linalg.norm(b-a), np.linalg.norm(c-a),
                                       np.linalg.norm(b-c)) / .00065)))
            i, j = np.tril_indices(n+1)
            points.append(a + (i-j)[:, None]/n*(b-a) + j[:, None]/n*(c-a))
        points = np.concatenate(points) @ frame[:3, :3].T + frame[:3, 3]
        surfaces.append(np.unique(np.round(points, 5), axis=0))
    return surfaces


def project(points, k):
    return points[..., :2] / points[..., 2:3] * [k[0, 0], k[1, 1]] + k[:2, 2]


def match_finger(points, camera_from_link, k, gray, depth):
    """Fit a screen translation to distal silhouette edges and depth to its interior.

    Returns a metric translation in optical coordinates; FK alone cannot match.
    """
    camera_points = points @ camera_from_link[:3, :3].T + camera_from_link[:3, 3]
    if camera_points[:, 2].min() <= .05:
        return None
    uv = np.rint(project(camera_points, k)).astype(int)
    search = 8
    lo, hi = uv.min(0) - search - 3, uv.max(0) + search + 4
    if np.any(lo < 0) or np.any(hi > gray.shape[::-1]):
        return None
    u, v = (uv - lo).T
    shape = tuple((hi-lo)[::-1])
    reference = np.full(shape, np.inf, np.float32)
    np.minimum.at(reference, (v, u), camera_points[:, 2])
    mask = np.isfinite(reference).astype('uint8')
    kernel = np.ones((3, 3), 'uint8')
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    rim = mask - cv2.erode(mask, kernel)
    interior = cv2.erode(mask, np.ones((5, 5), 'uint8')) & np.isfinite(reference)
    roi = np.s_[lo[1]:hi[1], lo[0]:hi[0]]
    d = depth[roi]
    # Silhouette evidence comes from the measured image, independent of the CAD projection.
    valid = np.isfinite(d) & (d > 0)
    clean = np.where(valid, d, 0.).astype(np.float32)
    depth_edges = ((np.abs(cv2.Sobel(clean, -1, 1, 0)) +
                    np.abs(cv2.Sobel(clean, -1, 0, 1))) > .045)
    edges = depth_edges | (cv2.Canny(gray[roi], 24, 70) != 0)
    distances = cv2.distanceTransform((~edges).astype('uint8'), cv2.DIST_L2, 3)
    # Fit the whole working finger first. Where the palm covers its base, the
    # tip still has two physical sides. Keep the rim of the complete CAD mesh
    # so the artificial cut across the middle cannot provide an image edge.
    distal_start = .012
    tip_start = (distal_start + points[:, 0].max()) / 2
    whole_interior = None
    for start in (distal_start, tip_start):
        segment = points[:, 0] > start
        region = np.zeros(shape, 'uint8')
        region[v[segment], u[segment]] = 1
        ey, ex = np.nonzero(rim & cv2.dilate(region, kernel))
        iy, ix = np.nonzero(interior & region)
        if len(ex) < 14 or len(ix) < 15:
            return None
        fit = _fit_visible_segment(distances, d, ey, ex, iy, ix, reference[iy, ix],
                                   search, whole_interior)
        if fit is not None:
            dx, dy, dz, support = fit
            center = np.median(camera_points[segment], axis=0)
            delta = center * (dz / center[2])
            delta[:2] += (center[2] + dz) * np.array([dx/k[0, 0], dy/k[1, 1]])
            return delta, np.c_[ex+lo[0]+dx, ey+lo[1]+dy], support
        whole_interior = iy, ix, reference[iy, ix]
    return None


def _fit_visible_segment(distances, depth, ey, ex, iy, ix, expected, search, whole_interior):
    best = None
    for dy in range(-search, search+1):
        for dx in range(-search, search+1):
            residual = distances[ey+dy, ex+dx]
            support = np.mean(residual <= 1.5)
            if support < .68:
                continue
            delta = depth[iy+dy, ix+dx] - expected
            good = np.isfinite(delta) & (np.abs(delta) < .012)
            if good.mean() < .78:
                continue
            dz = float(np.median(delta[good]))
            if np.median(np.abs(delta[good] - dz)) > .0025:
                continue
            if whole_interior is not None:
                wy, wx, full_expected = whole_interior
                observed = depth[wy+dy, wx+dx]
                diff = observed - full_expected
                valid_depth = np.isfinite(observed) & (observed > 0)
                foreground = valid_depth & (diff < -.012)
                explained = foreground | (valid_depth & (np.abs(diff) < .012))
                # Missing depth or a farther background cannot explain the hidden base.
                if not foreground.any() or explained.mean() < .78:
                    continue
            score = np.mean(np.minimum(residual, 5)) + .012 * np.hypot(dx, dy) + 25*abs(dz)
            if best is None or score < best[0]:
                best = score, dx, dy, dz, float(support)
    return best[1:] if best is not None else None


def insertion_alignment_ok(metrics, recipe):
    # stem_left/right cover the entire straight sweep, including both endpoints.
    return (min(metrics['stem_left'], metrics['stem_right']) >= 0.
            and min(metrics['upper'], metrics['lower']) >= recipe['alignment_clearance']
            and metrics['front'] >= recipe['pregrasp_plane_clearance'])


def alignment_metrics(left, right, center, normal, up, front, height_offset, advance):
    """Swept finger clearances relative to the two inner plate surfaces and stem."""
    side = np.cross(up, normal)
    side /= np.linalg.norm(side)
    left, right = np.asarray(left), np.asarray(right)
    points = np.concatenate((left, right))
    # Inner jaw faces define the aperture centre, outer plate faces define the
    # forbidden approach plane. CAD inner plate heights are +/-20 mm.
    left_inner, right_inner = (left-center) @ side, (right-center) @ side
    z = (points-center) @ up
    height = (z.min()+z.max())/2 - height_offset
    z_advance = advance @ up
    lateral_advance = advance @ side
    left_edge, right_edge = left_inner.min(), right_inner.max()
    half_stem = .005  # Half the CAD stem width (10 mm).
    return dict(lateral=float((left_edge + right_edge)/2 + lateral_advance),
                lateral_limit=float((left_edge - right_edge)/2 - half_stem),
                height=float(height),
                upper=float(.020-z.max()-max(0., z_advance)), lower=float(.020+z.min()+min(0., z_advance)),
                stem_left=float(left_edge+min(0., lateral_advance)-half_stem),
                stem_right=float(-right_edge-max(0., lateral_advance)-half_stem),
                front=float(front - (points @ normal).max()))


def visible_fingertips(gray, u, v, scale):
    """Match the exposed tips independently, even if the palm joins their bases.

    Template and search offsets are calibrated in pixels at 380 mm optical
    range and fx=606. Return measured inner contours, never projected edges.
    """
    if not .65 <= scale <= 1.6:
        return None
    template = np.zeros((29, 34), np.uint8)
    cv2.fillPoly(template, [np.array([[21, 6], [24, 7], [25, 28], [0, 28], [5, 14]], np.int32)], 255)
    template = cv2.resize(template, None, fx=scale, fy=scale)
    h, w = template.shape
    contours = []
    scores = []
    for sign in (1, -1):
        tip = template if sign == 1 else template[:, ::-1]
        cx = u + round((16 - 40*sign)*scale)
        x0, y0 = max(0, cx-round(50*scale)), max(0, v-round(48*scale))
        x1, y1 = min(gray.shape[1], cx+round(50*scale)), min(gray.shape[0], v+round(56*scale))
        if x1-x0 < w or y1-y0 < h:
            return None
        corr = cv2.matchTemplate(gray[y0:y1, x0:x1], 255-tip, cv2.TM_CCOEFF_NORMED)
        _, score, _, (x, y) = cv2.minMaxLoc(corr)
        x, y = x+x0, y+y0
        patch = gray[y:y+h, x:x+w]
        dark, light = np.median(patch[tip > 200]), np.median(patch[tip < 20])
        if score < .58 or dark > 80 or light-dark < 35:
            return None
        scores.append(score)
        # Look from the open gap outwards for the actual black/bright boundary.
        rows = np.arange(round(12*scale), h)
        strip = patch[rows, ::-sign] < dark + .30*(light-dark)
        start = np.argmax(strip, axis=1)
        valid = ((start >= 5*scale) & (start <= 13*scale)
                 & (strip.sum(axis=1) >= 10*scale))
        if valid.sum() < len(rows)*.50:
            return None
        cols = w-1-start if sign == 1 else start
        contours.append(np.c_[x+cols[valid], y+rows[valid]])
    left, right = (np.median(p, axis=0) for p in contours)
    if (sum(scores) < 1.45 or abs(left[1]-right[1]) > 20*scale
            or not 58*scale < right[0]-left[0] < 99*scale):
        return None
    return contours


def fingertip_edges(gray, depth, k, distortion, camera, tcp):
    """Recover each RGB edge's depth from the same scanline inside its finger."""
    if gray.shape != (480, 640) or depth.shape != gray.shape:
        return None
    origin = tcp[:3, 3]
    optical = camera[:3, :3].T @ (origin - camera[:3, 3])
    axis = tcp[:2, 0]
    if optical[2] <= .05 or np.linalg.norm(axis) < .9:
        return None
    uv, _ = cv2.projectPoints(optical.reshape(1, 3), np.zeros(3), np.zeros(3), k, distortion)
    scale = k[0, 0] / 606. * .38 / optical[2]
    tips = visible_fingertips(gray, *np.rint(uv.ravel()).astype(int), scale)
    if tips is None:
        return None
    axis = axis / np.linalg.norm(axis)
    side = np.array([-axis[1], axis[0], 0.])
    edges, pixels = [], []
    for sign, tip in zip((1, -1), tips):
        # Stereo often has holes right at the discontinuity. Do not interpolate
        # from the palm, the opposite finger, the background or a prior frame.
        cols = tip[:, :1] - sign*np.arange(round(3*scale), round(15*scale))
        rows = tip[:, 1:2]
        z = depth[rows, cols]
        good = (gray[rows, cols] < 85) & (abs(z-optical[2]) < .038)
        valid = good.sum(axis=1) >= 4
        if valid.sum() < 6:
            return None
        z = np.nanmedian(np.where(good[valid], z[valid], np.nan), axis=1)
        rays = cv2.undistortPoints(tip[valid].astype(np.float32), k, distortion).reshape(-1, 2)
        local = (np.c_[rays, np.ones(len(z))]*z[:, None]) @ camera[:3, :3].T + camera[:3, 3] - origin
        lateral = local @ side
        keep = ((abs(local[:, :2] @ axis) < .045) & (abs(local[:, 2]) < .04)
                & (sign*lateral > .006) & (sign*lateral < .055))
        if keep.sum() < 6 or np.ptp(lateral[keep]) > .006:
            return None
        edges.append(float(np.median(lateral[keep]) + origin @ side))
        pixels.append(tip[valid][keep])
    if not .036 < edges[0]-edges[1] < .063:
        return None
    return side, tuple(edges), pixels


def trained_finger_edges(model, bgr, depth, k, distortion, camera, tcp):
    """Find the visible inner edges in one RGB-D frame, at a common depth along the jaws.

    The learned foreground model is from the 640x480 real pickup camera. The
    crop follows the projected TCP. TF sets the working region and axes, but
    must not contribute pixels to the two measured masks or their inner edges.
    """
    if bgr.shape[:2] != (480, 640) or depth.shape != bgr.shape[:2]:
        return None
    optical = camera[:3,:3].T @ (tcp[:3,3] - camera[:3,3])
    if optical[2] <= .05:
        return None
    uv, _ = cv2.projectPoints(optical.reshape(1,3), np.zeros(3), np.zeros(3), k, distortion)
    u,v = np.rint(uv.ravel()).astype(int)
    x0,x1 = max(0,u-129), min(640,u+161)
    y0,y1 = max(0,v-51), min(480,v+42)
    if x1-x0 < 20 or y1-y0 < 20:
        return None
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)
    sat = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)[:,:,1]
    blur = cv2.GaussianBlur(gray,(5,5),0)
    mm = np.clip(np.nan_to_num(depth, nan=0., posinf=0., neginf=0.)*1000,0,65535).astype(np.uint16)
    median = cv2.medianBlur(mm,5)
    roi = np.s_[y0:y1,x0:x1]
    features = np.stack([gray[roi],sat[roi],blur[roi],(gray-blur)[roi],np.minimum(mm[roi],800)/5.,
                         np.where(mm[roi]>0,median[roi]/5.,0.)],axis=-1).astype(np.float32)
    mask = model.predict(features.reshape(-1,6))[1].reshape(features.shape[:2]).astype(np.uint8)
    mask = cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
    n,labels,stats,centroids = cv2.connectedComponentsWithStats(mask)
    candidates = sorted((i for i in range(1,n) if stats[i,4]>30),key=lambda i:stats[i,4],reverse=True)[:2]
    if len(candidates) != 2:
        return None
    axis = tcp[:2,0].copy()
    norm = np.linalg.norm(axis)
    if norm < 1.e-9:
        return None
    axis /= norm
    side = np.array([-axis[1],axis[0]])
    origin = tcp[:3,3]
    clouds = []
    kernel = np.ones((3,3),np.uint8)
    for i in candidates:
        binary = (labels == i).astype(np.uint8)
        vv,uu = np.nonzero(cv2.erode(binary,kernel,borderType=cv2.BORDER_CONSTANT,borderValue=0) & (mm[roi]>0))
        if len(vv) < 30:
            return None
        uu += x0
        vv += y0
        rays = cv2.undistortPoints(np.c_[uu,vv].astype(np.float32),k,distortion).reshape(-1,2)
        optical = np.c_[rays,np.ones(len(rays))]*depth[vv,uu,None]
        local = optical @ camera[:3,:3].T + camera[:3,3] - origin
        x, y = local[:,:2] @ axis, local[:,:2] @ side
        # Exclude tape/floor and distant black structures from the measured aperture.
        keep = ((local[:,2] >= -.02) & (local[:,2] <= .06) & (abs(x) < .09) & (abs(y) < .10))
        if np.count_nonzero(keep)<30:
            return None
        clouds.append((x[keep], y[keep], np.c_[uu[keep],vv[keep]]))
    clouds.sort(key=lambda q:-float(np.median(q[1])))  # robot left, then right
    left,right = clouds
    if np.median(left[1]) <= np.median(right[1]):
        return None
    low = max(np.percentile(left[0],8),np.percentile(right[0],8))
    high = min(np.percentile(left[0],92),np.percentile(right[0],92))
    if high-low < .007:
        return None
    along = (low+high)/2
    sections = [y[abs(x-along) <= .005] for x,y,_ in clouds]
    if min(map(len,sections))<10:
        return None
    edges = (float(np.percentile(sections[0],10)),float(np.percentile(sections[1],90)))
    if not .010 < edges[0]-edges[1] < .10:
        return None
    return np.r_[side,0.], tuple(e + origin[:2] @ side for e in edges), [p for _,_,p in clouds]
