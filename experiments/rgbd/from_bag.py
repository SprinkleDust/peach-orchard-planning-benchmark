"""Pure RGB-D odometry and time-matched comparison with recorded FAST-LIO."""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np
import rosbag
from scipy.spatial.transform import Rotation

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("bag", type=Path)
parser.add_argument("output", type=Path)
parser.add_argument("--transforms", type=Path,
                    default=Path(__file__).with_name("camera_transforms.csv"))
args = parser.parse_args()
OUT = args.output
OUT.mkdir(parents=True, exist_ok=True)
COLOR = "/camera_l/color/image_raw"
DEPTH = "/camera_l/depth/image_rect_raw"
OFT = "camera_l_color_optical_frame"
DFT = "camera_l_depth_optical_frame"


def matrix(position, quaternion):
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    transform[:3, 3] = position
    return transform


def body_transform(frame):
    path = np.eye(4)
    while frame != "body":
        parent, edge = transforms[frame]
        path = edge @ path
        frame = parent
    return path


with args.transforms.open(encoding="utf-8-sig") as handle:
    transforms = {
        row["child_frame"]: (row["parent_frame"], np.array([
            [float(row[f"m{i}{j}"]) for j in range(4)] for i in range(4)
        ]))
        for row in csv.DictReader(handle)
    }

body_color = body_transform(OFT)
color_depth = np.linalg.inv(body_color) @ body_transform(DFT)
orb = cv2.ORB_create(nfeatures=1800, fastThreshold=12)
matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
cv2.setNumThreads(2)
cv2.setRNGSeed(7)


def image(message, dtype, channels=1):
    stride = message.step // np.dtype(dtype).itemsize
    return np.frombuffer(message.data, dtype=dtype).reshape(message.height, stride)[
        :, :message.width * channels].reshape(message.height, message.width, channels)


def features(rgb, depth, color_info, depth_info):
    if rgb.encoding not in ("rgb8", "bgr8") or depth.encoding != "16UC1" or depth.is_bigendian:
        raise ValueError((rgb.encoding, depth.encoding, depth.is_bigendian))
    gray = cv2.cvtColor(image(rgb, np.uint8, 3),
                       cv2.COLOR_RGB2GRAY if rgb.encoding == "rgb8" else cv2.COLOR_BGR2GRAY)
    raw = image(depth, "<u2")[:, :, 0]
    ys, xs = np.where((raw >= 250) & (raw <= 6000))
    z = raw[ys, xs].astype(np.float32) / 1000
    intr = np.asarray(depth_info.P).reshape(3, 4)
    xyz = np.column_stack(((xs-intr[0, 2])*z/intr[0, 0], (ys-intr[1, 2])*z/intr[1, 1], z))
    xyz = xyz @ color_depth[:3, :3].T + color_depth[:3, 3]
    k = np.asarray(color_info.K).reshape(3, 3)
    d = np.asarray(color_info.D)
    rectified = cv2.undistort(gray, k, d)
    xyz = xyz[xyz[:, 2] > 0]
    uv = np.rint((xyz @ k.T)[:, :2] / xyz[:, 2, None]).astype(np.int32)
    h, w = gray.shape
    valid = (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
    flat = np.full(h*w, np.inf, dtype=np.float32)
    np.minimum.at(flat, uv[valid, 1]*w+uv[valid, 0], xyz[valid, 2])
    kp, desc = orb.detectAndCompute(rectified, None)
    points = np.array([point.pt for point in kp], dtype=np.float32).reshape(-1, 2)
    ij = np.rint(points).astype(int)
    z = flat.reshape(h, w)[np.clip(ij[:, 1], 0, h-1), np.clip(ij[:, 0], 0, w-1)]
    xyz = np.full((len(points), 3), np.nan, dtype=np.float32)
    valid = np.isfinite(z)
    xyz[valid] = np.column_stack(((points[valid, 0]-k[0, 2])*z[valid]/k[0, 0],
                                  (points[valid, 1]-k[1, 2])*z[valid]/k[1, 1], z[valid]))
    return points, desc, xyz, k, len(xs)/(h*w)


def motion(previous, current):
    _, desc0, xyz, _, _ = previous
    uv, desc1, _, k, _ = current
    if desc0 is None or desc1 is None or len(desc1) < 2:
        return None, 0
    good = []
    used = set()
    for a, b in sorted(matcher.knnMatch(desc0, desc1, k=2), key=lambda pair: pair[0].distance):
        if a.distance < 0.75*b.distance and a.trainIdx not in used and np.isfinite(xyz[a.queryIdx, 2]):
            used.add(a.trainIdx)
            good.append((a.queryIdx, a.trainIdx))
    if len(good) < 24:
        return None, len(good)
    idx = np.asarray(good)
    obj, pix = xyz[idx[:, 0]], uv[idx[:, 1]]
    ok, rot, trans, inliers = cv2.solvePnPRansac(obj, pix, k, None, iterationsCount=140,
                                                reprojectionError=2.5, confidence=0.995,
                                                flags=cv2.SOLVEPNP_EPNP)
    n = 0 if inliers is None else len(inliers)
    if not ok or n < 20 or n/len(good) < 0.43:
        return None, n
    j = inliers[:, 0]
    if np.ptp(pix[j, 0]) < 70 or np.ptp(pix[j, 1]) < 50:
        return None, n
    rot, trans = cv2.solvePnPRefineLM(obj[j], pix[j], k, None, rot, trans)
    if np.linalg.norm(trans) > 0.65 or np.linalg.norm(rot) > 0.55:
        return None, n
    delta = np.eye(4)
    delta[:3, :3] = cv2.Rodrigues(rot)[0]
    delta[:3, 3] = trans[:, 0]
    return np.linalg.inv(delta), n


def stamp(msg):
    return msg.header.stamp.to_sec()


def process():
    info, images = {}, {}
    fast, records, diagnostics = [], [], []
    anchor, anchor_time, pose = None, None, np.eye(4)
    last_attempt, segment = -np.inf, -1
    names = [COLOR, DEPTH, "/camera_l/color/camera_info", "/camera_l/depth/camera_info", "/Odometry"]
    with rosbag.Bag(str(args.bag)) as bag:
        for topic, msg, _ in bag.read_messages(topics=names):
            if topic == "/Odometry":
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                fast.append((stamp(msg), matrix([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])))
                continue
            if topic.endswith("camera_info"):
                info[topic.split("/")[2]] = msg
                continue
            images[topic] = msg
            if len(images) != 2 or len(info) != 2:
                continue
            color, depth = images[COLOR], images[DEPTH]
            t, td = stamp(color), stamp(depth)
            if abs(t-td) > 0.022:
                del images[COLOR if t < td else DEPTH]
                continue
            images.clear()
            if t-last_attempt < 0.085:
                continue
            last_attempt = t
            current = features(color, depth, info["color"], info["depth"])
            if anchor is None or t-anchor_time > 0.7:
                pose, segment = np.eye(4), segment+1
                anchor, anchor_time = current, t
                records.append((t, segment, pose @ np.linalg.inv(body_color)))
                status, inliers = "start", 0
            else:
                delta, inliers = motion(anchor, current)
                status = "lost"
                if delta is not None:
                    pose = pose @ delta
                    anchor, anchor_time = current, t
                    records.append((t, segment, pose @ np.linalg.inv(body_color)))
                    status = "tracked"
            diagnostics.append((t, abs(t-td), current[-1], segment, status, inliers))
            if len(diagnostics) % 400 == 0:
                print(f"{len(diagnostics)} image pairs, {len(records)} poses, segment {segment}", flush=True)
    return fast, records, diagnostics


def write_poses(name, rows):
    with (OUT / name).open("w") as handle:
        for t, m in rows:
            values = [t, *m[:3, 3], *Rotation.from_matrix(m[:3, :3]).as_quat()]
            handle.write(" ".join(f"{x:.9f}" for x in values)+"\n")


def compare(fast, records, diagnostics):
    from scipy.spatial.transform import Slerp
    from collections import Counter

    ft = np.asarray([t for t, _ in fast])
    fm = np.asarray([m for _, m in fast])
    assert np.all(np.diff(ft) > 0)
    write_poses("fast_lio.tum", fast)
    with (OUT / "tracking.csv").open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["time", "rgb_depth_offset_s", "valid_depth_fraction", "segment", "status", "inliers"])
        writer.writerows(diagnostics)
    results = []
    for segment in sorted({s for _, s, _ in records}):
        rows = [(t, m) for t, s, m in records if s == segment]
        if len(rows) < 10 or rows[-1][0]-rows[0][0] < 1:
            continue
        t = np.asarray([t for t, _ in rows])
        v = np.asarray([m for _, m in rows])
        write_poses(f"visual_segment_{segment}.tum", rows)
        right = np.searchsorted(ft, t)
        keep = (right > 0) & (right < len(ft))
        right_safe = right.clip(1, len(ft)-1)
        keep &= ft[right_safe]-ft[right_safe-1] < 0.18
        t, v = t[keep], v[keep]
        if len(t) < 10:
            continue
        p = np.column_stack([np.interp(t, ft, fm[:, i, 3]) for i in range(3)])
        orient = Slerp(ft, Rotation.from_matrix(fm[:, :3, :3]))(t).as_matrix()
        q = v[:, :3, 3]
        u, _, vh = np.linalg.svd((q-q.mean(0)).T @ (p-p.mean(0)))
        sign = np.linalg.det(u @ vh)
        r = vh.T @ np.diag([1, 1, sign]) @ u.T
        qa = (q-q.mean(0)) @ r.T + p.mean(0)
        error = np.linalg.norm(p-qa, axis=1)
        rel_pos, rel_yaw = [], []
        for i, j in enumerate(np.searchsorted(t, t+1.0)):
            if j >= len(t) or t[j]-t[i] > 1.15:
                continue
            dv = v[i, :3, :3].T @ (q[j]-q[i])
            df = orient[i].T @ (p[j]-p[i])
            rel_pos.append(np.linalg.norm(dv-df))
            rv = v[i, :3, :3].T @ v[j, :3, :3]
            rf = orient[i].T @ orient[j]
            rel_yaw.append(np.degrees(Rotation.from_matrix(rv.T @ rf).magnitude()))
        np.savetxt(OUT / f"comparison_segment_{segment}.csv",
                   np.column_stack([t,p,qa,error]), delimiter=",",
                   header="time,fast_x,fast_y,fast_z,visual_aligned_x,visual_aligned_y,visual_aligned_z,position_difference_m",
                   comments="")
        results.append(dict(segment=segment, poses=len(t), start_s=float(t[0]-ft[0]),
                            duration_s=float(t[-1]-t[0]),
                            visual_length_m=float(np.linalg.norm(np.diff(q,axis=0),axis=1).sum()),
                            fast_length_m=float(np.linalg.norm(np.diff(p,axis=0),axis=1).sum()),
                            position_rmse_m=float(np.sqrt(np.mean(error**2))),
                            rpe_1s_pairs=len(rel_pos),
                            rpe_1s_translation_median_m=float(np.median(rel_pos)) if rel_pos else None,
                            rpe_1s_rotation_median_deg=float(np.median(rel_yaw)) if rel_yaw else None))
    report = dict(fast_poses=len(fast), visual_poses=len(records),
                  status=dict(Counter(r[4] for r in diagnostics)),
                  paired_offset_ms_p50_p95=(1000*np.percentile([r[1] for r in diagnostics],[50,95])).tolist(),
                  valid_depth_fraction_p50_p95=np.percentile([r[2] for r in diagnostics],[50,95]).tolist(),
                  segments=results)
    (OUT / "summary.json").write_text(json.dumps(report, indent=2)+"\n")
    print(json.dumps(report,indent=2))


if __name__ == "__main__":
    compare(*process())
