I rewrote the binding, sync and weld logic as a new `runtime.py` module, plus a small set of edits for `core.py` and `__init__.py`. None of it has been run in Blender. Three files didn't make it into my input: `spline_math.txt`, `__init__.txt` and `blender_manifest.txt`. I also only saw parts of the operator, UI and overlay sections of `core.txt`. So the new code keeps all the names the rest of the add-on calls, and there's one assumption you need to check (step 4 below).

## Why F merged a curve you didn't select

These are the causes I found in the code, from most to least certain:

1. **Each binding is matched to a curve by its position in the spline list.** The binding table is a plain list, so binding `i` drives whatever spline is currently at index `i`. When F joins two splines, the list shifts and loops can end up driven by the wrong spline. The 1.1.20 guard only notices when the *count* of splines changes. It then turns off `mio3p_live`, and since `sync_controller` exits early when `mio3p_live` is off, the "recover after undo" code never runs.
2. **Welds are matched the same way, and they run before that guard.** `_depsgraph_handler` calls `_propagate_welds_from_controller` first. That function finds welded points by `spline_index`/`point_index`, which point at different splines after a join. It compares the new position with `last_world`, decides the point "moved", and drags all the other weld members there. That physically moves points on curves you never selected. The log shows the moment of the break: `splines=8, bindings=9`.
3. **Hidden or stacked selection is a likely contributor (not confirmed).** Welded endpoints sit exactly on top of each other. Handles are hidden. In multi-object Edit Mode, F runs on every object in the mode. Any of these can make F act on a point you can't see is selected.

## Why it was slow

- `_resolve_target`, `_resolve_weld_member` and the Curve branch of the depsgraph handler each loop over all of `bpy.data.objects`, and this happens for every weld member and every sync.
- Every depsgraph update parses the weld JSON on all controllers, and every weld propagation writes it back to ID properties.
- When any point moves, all splines are recomputed (in your log, 9 splines and 130 vertices per update). Vertices are then written one by one through RNA, followed by a full `mesh.update()`.
- Handles are written one point at a time with Vector maths.

The new code keeps everything live; it just does less work per update. The object lookup is cached. Welds stay in memory and are written to the file only when they actually change. Only splines whose anchors or handles changed are recomputed. Points, handles and vertices are read and written in bulk with numpy (`foreach_get`/`foreach_set`), and the mesh is updated with `mesh.update_tag()`.

## The new binding model

- Each mesh loop is tied to its spline by **the anchors' positions**, not by its index in the list.
- When the spline structure changes (F between two splines, F on the two ends of one spline, reversed direction, inserting or deleting points), the code matches the new splines to the old ones by anchor position. Then it re-maps each vertex's `t` **within its own Bezier segment** (A→B), so nothing jumps.
- Welds are re-mapped the same way.
- Undo/redo of F works: Edit Mode undo restores the curve but not the object's ID properties, so the code keeps a history of bindings and restores the one whose structure matches.
- F on a controller goes through a new operator. It requires **exactly two selected endpoints**, clears any hidden handle selection and the selection on other objects in Edit Mode, and then calls the built-in `curve.make_segment`. On ordinary curves the operator doesn't apply (its poll check fails), so the built-in F runs as usual.

### 1. New file `runtime.py`

```python
# SPDX-License-Identifier: GPL-3.0-or-later
"""
Mio3 Flex Persistent Curves - runtime core.

Binding model
-------------
A spline binding is a mesh vertex chain (vert_indices) plus, per vertex, a
normalized arc-length parameter t along the evaluated Bezier path.

Bindings are tied to splines by anchor identity (anchor positions), not by the
spline's index in curve.splines. When Blender restructures the curve
(F / Make Segment, closing, reversing, undo/redo) the bindings are re-matched
geometrically and every t is remapped per Bezier segment, so vertices stay on
the segment they belonged to. Weld references are remapped the same way.
"""

import json
import uuid
from contextlib import contextmanager

import bpy
import numpy as np
from bpy.app.handlers import persistent
from mathutils import Vector

from . import spline_math

CONTROLLER_TAG = "mio3p_controller"
TARGET_TAG = "mio3p_target"
TARGET_UUID_KEY = "mio3p_target_uuid"
OBJECT_UUID_KEY = "mio3p_object_uuid"
VERT_INDICES_KEY = "mio3p_vert_indices"
PARAMS_KEY = "mio3p_params"
IS_CLOSED_KEY = "mio3p_is_closed"
SPLINE_BINDINGS_KEY = "mio3p_spline_bindings"
WELD_GROUPS_KEY = "mio3p_weld_groups"
VERT_COUNT_KEY = "mio3p_target_vert_count"

ANCHOR_TOL = 1e-5   # local-space tolerance for "same anchor" (F does not move points)
HANDLE_TOL = 1e-6
MESH_TOL = 1e-7
WELD_TOL_SQ = 1e-12
HISTORY_LIMIT = 32


# ---------------------------------------------------------------------------
# Logging / re-entrancy guard
# ---------------------------------------------------------------------------

def _log_enabled():
    try:
        addon = bpy.context.preferences.addons.get(__package__)
        return bool(addon and getattr(addon.preferences, "debug_log_enabled", False))
    except Exception:
        return False


def _log(message, exc=None):
    from .core import debug_log  # lazy import: core imports this module
    debug_log(message, exc)


_guard_depth = 0


@contextmanager
def guarded():
    """Suppress the depsgraph handler while the add-on itself writes data."""
    global _guard_depth
    _guard_depth += 1
    try:
        yield
    finally:
        _guard_depth -= 1


def is_guarded():
    return _guard_depth > 0


def is_controller(obj):
    try:
        return obj is not None and obj.type == 'CURVE' and bool(obj.get(CONTROLLER_TAG, False))
    except ReferenceError:
        return False


# ---------------------------------------------------------------------------
# Object index (replaces per-call scans of bpy.data.objects)
# ---------------------------------------------------------------------------

class _Index:
    stamp = -1
    by_uuid = {}
    controllers = []
    by_curve = {}
    misses = set()
    duplicates = []


def invalidate_index():
    _Index.stamp = -1


def _rebuild_index():
    by_uuid, controllers, by_curve, duplicates = {}, [], {}, []
    for obj in bpy.data.objects:
        value = obj.get(OBJECT_UUID_KEY)
        if value:
            value = str(value)
            if value in by_uuid:
                duplicates.append(obj)  # Shift+D copies custom properties
            else:
                by_uuid[value] = obj
        if obj.type == 'CURVE' and obj.get(CONTROLLER_TAG, False):
            controllers.append(obj)
            if obj.data is not None:
                by_curve.setdefault(obj.data.as_pointer(), []).append(obj)
    _Index.by_uuid = by_uuid
    _Index.controllers = controllers
    _Index.by_curve = by_curve
    _Index.duplicates = duplicates
    _Index.misses = set()
    _Index.stamp = len(bpy.data.objects)


def _index():
    if _Index.stamp != len(bpy.data.objects):
        _rebuild_index()
    return _Index


def find_by_uuid(value):
    if not value:
        return None
    value = str(value)
    idx = _index()
    obj = idx.by_uuid.get(value)
    if obj is not None:
        try:
            if obj.get(OBJECT_UUID_KEY) == value:
                return obj
        except ReferenceError:
            pass
    elif value in idx.misses:
        return None
    _rebuild_index()
    obj = _Index.by_uuid.get(value)
    if obj is None:
        _Index.misses.add(value)
    return obj


def ensure_object_uuid(obj):
    """Write-context only (operators/handlers), never from draw/poll."""
    if obj is None:
        return None
    value = obj.get(OBJECT_UUID_KEY)
    if not value:
        value = uuid.uuid4().hex
        obj[OBJECT_UUID_KEY] = value
        invalidate_index()
    return str(value)


def _fix_duplicate_uuids():
    """Give duplicated controllers/meshes their own identity (write context)."""
    idx = _index()
    if not idx.duplicates:
        return
    for obj in list(idx.duplicates):
        try:
            obj[OBJECT_UUID_KEY] = uuid.uuid4().hex
            if is_controller(obj) and WELD_GROUPS_KEY in obj:
                del obj[WELD_GROUPS_KEY]  # copied welds referenced the original
        except ReferenceError:
            pass
    invalidate_index()
    _reset_welds()


def peek_target(controller):
    """Read-only target lookup (safe in draw/poll)."""
    if not is_controller(controller):
        return None
    obj = find_by_uuid(controller.get(TARGET_UUID_KEY))
    if obj is not None and obj.type == 'MESH':
        return obj
    name = controller.get(TARGET_TAG)
    obj = bpy.data.objects.get(name) if name else None
    return obj if obj is not None and obj.type == 'MESH' else None


def resolve_target(controller):
    """Target lookup with legacy name -> UUID migration (write context)."""
    target = peek_target(controller)
    if target is None:
        return None
    target_uuid = ensure_object_uuid(target)
    if controller.get(TARGET_UUID_KEY) != target_uuid:
        controller[TARGET_UUID_KEY] = target_uuid
    if controller.get(TARGET_TAG) != target.name:
        controller[TARGET_TAG] = target.name
    return target


def controllers_for_target(target):
    if target is None:
        return []
    target_uuid = target.get(OBJECT_UUID_KEY)
    result = []
    for controller in _index().controllers:
        try:
            controller_uuid = controller.get(TARGET_UUID_KEY)
            if target_uuid and controller_uuid:
                matches = controller_uuid == target_uuid
            else:
                matches = controller.get(TARGET_TAG) == target.name
        except ReferenceError:
            continue
        if matches:
            result.append(controller)
    return sorted(result, key=lambda o: o.name.casefold())


def controllers_for_controller(controller):
    if not is_controller(controller):
        return []
    target = peek_target(controller)
    if target is not None:
        return controllers_for_target(target)
    return sorted(
        [obj for obj in _index().controllers if peek_target(obj) is None],
        key=lambda o: o.name.casefold(),
    )


# ---------------------------------------------------------------------------
# Bindings
# ---------------------------------------------------------------------------

class Binding:
    __slots__ = ("verts", "t", "closed")

    def __init__(self, verts=(), t=(), closed=False):
        self.verts = np.asarray(verts, dtype=np.int64).reshape(-1)
        self.t = np.asarray(t, dtype=np.float64).reshape(-1)
        self.closed = bool(closed)

    def copy(self):
        return Binding(self.verts.copy(), self.t.copy(), self.closed)

    def as_dict(self):
        return {
            "vert_indices": [int(i) for i in self.verts],
            "params": [{"t": float(x)} for x in self.t],
            "is_closed": self.closed,
        }


def _bindings_from_dicts(items):
    out = []
    for item in items:
        try:
            verts = [int(i) for i in item.get("vert_indices", [])]
            ts = [float(p.get("t", 0.0)) for p in item.get("params", [])]
        except Exception:
            verts, ts = [], []
        if len(verts) != len(ts):
            verts, ts = [], []
        out.append(Binding(verts, ts, item.get("is_closed", False)))
    return out


def load_spline_bindings(controller):
    """Dict-format API kept for existing operators."""
    raw = controller.get(SPLINE_BINDINGS_KEY, "")
    if raw:
        try:
            data = json.loads(raw)
            if isinstance(data, list):
                return data
        except Exception:
            pass
    try:
        indices = json.loads(controller.get(VERT_INDICES_KEY, "[]"))
        params = json.loads(controller.get(PARAMS_KEY, "[]"))
        if indices and len(indices) == len(params):
            return [{
                "vert_indices": indices,
                "params": params,
                "is_closed": bool(controller.get(IS_CLOSED_KEY, False)),
            }]
    except Exception:
        pass
    return []


def _write_bindings(controller, bindings):
    clean = [b.as_dict() for b in bindings]
    raw = json.dumps(clean, separators=(",", ":"))
    controller[SPLINE_BINDINGS_KEY] = raw
    if clean:
        controller[VERT_INDICES_KEY] = json.dumps(clean[0]["vert_indices"])
        controller[PARAMS_KEY] = json.dumps(clean[0]["params"])
        controller[IS_CLOSED_KEY] = clean[0]["is_closed"]
    return raw


def store_spline_bindings(controller, bindings):
    """Public store (creation / merge operators). Resets runtime state."""
    items = [b if isinstance(b, Binding) else _bindings_from_dicts([b])[0] for b in bindings]
    _write_bindings(controller, items)
    drop_state(controller)


def store_binding(controller, vert_indices, params, is_closed):
    store_spline_bindings(controller, [{
        "vert_indices": vert_indices, "params": params, "is_closed": is_closed,
    }])


def store_target_vert_count(controller, target):
    try:
        controller[VERT_COUNT_KEY] = int(len(target.data.vertices))
    except Exception:
        pass


_topology_warned = set()


def _topology_ok(controller, target):
    stored = controller.get(VERT_COUNT_KEY)
    if stored is None:
        return True
    current = len(target.data.vertices)
    if int(stored) == current:
        _topology_warned.discard(_state_key(controller))
        return True
    key = _state_key(controller)
    if key not in _topology_warned:
        _topology_warned.add(key)
        msg = (f"'{controller.name}': target mesh topology changed "
               f"(was {stored} verts, now {current}). Live sync paused for this controller.")
        print(f"[Mio3 Persistent] {msg}")
        _log(f"TOPOLOGY MISMATCH: {msg}")
    return False


# ---------------------------------------------------------------------------
# Per-controller runtime state
# ---------------------------------------------------------------------------

class _Snap:
    """Last evaluated state of one spline."""
    __slots__ = ("anchors", "cyclic", "arc", "key")

    def __init__(self, anchors, cyclic, arc, key):
        self.anchors = anchors  # (n, 3) float64, local space
        self.cyclic = cyclic
        self.arc = arc          # normalized arc length at anchors (n, or n+1 if cyclic) or None
        self.key = key          # bytes fingerprint (anchors + handles + cyclic)


class _State:
    __slots__ = ("bindings", "snaps", "raw", "frame", "history", "broken")

    def __init__(self, bindings, raw):
        self.bindings = bindings
        self.snaps = None
        self.raw = raw
        self.frame = None
        self.history = []
        self.broken = False


_states = {}


def _state_key(controller):
    return controller.get(OBJECT_UUID_KEY) or controller.as_pointer()


def _get_state(controller):
    key = _state_key(controller)
    st = _states.get(key)
    if st is None:
        st = _State(
            _bindings_from_dicts(load_spline_bindings(controller)),
            controller.get(SPLINE_BINDINGS_KEY, ""),
        )
        _states[key] = st
    return st


def drop_state(controller):
    key = _state_key(controller)
    _states.pop(key, None)
    _topology_warned.discard(key)


# ---------------------------------------------------------------------------
# Geometry (numpy)
# ---------------------------------------------------------------------------

def _mat(matrix):
    a = np.array(matrix, dtype=np.float64)
    return a[:3, :3], a[:3, 3]


def _xf(points, m3, mt):
    return points @ m3.T + mt


def _get_vec(collection, attr, n):
    buf = np.empty(n * 3, dtype=np.float32)
    if n:
        collection.foreach_get(attr, buf)
    return buf.reshape(n, 3)


class _Cur:
    __slots__ = ("anchors32", "cyclic", "bezier")

    def __init__(self, anchors32, cyclic, bezier):
        self.anchors32 = anchors32
        self.cyclic = cyclic
        self.bezier = bezier


def _read_structure(curve):
    out = []
    for spline in curve.splines:
        if spline.type == 'BEZIER':
            anchors = _get_vec(spline.bezier_points, "co", len(spline.bezier_points))
        else:
            n = len(spline.points)
            buf = np.empty(n * 4, dtype=np.float32)
            if n:
                spline.points.foreach_get("co", buf)
            anchors = buf.reshape(n, 4)[:, :3].copy()
        out.append(_Cur(anchors, bool(spline.use_cyclic_u), spline.type == 'BEZIER'))
    return out


def _mio3_handles_world(world, clamp):
    handles = spline_math.calc_bezier_handles([Vector(p) for p in world], clamp)
    left = np.array([tuple(h[0]) for h in handles], dtype=np.float64)
    right = np.array([tuple(h[1]) for h in handles], dtype=np.float64)
    return left, right


def _sample_bezier(co, hl, hr, cyclic, segments):
    """Sample like Blender's resolution_u. Returns (points, anchor_sample_indices)."""
    n = len(co)
    m = n if cyclic else n - 1
    p0 = co[:m]
    p1 = hr[:m]
    p2 = np.roll(hl, -1, axis=0)[:m]
    p3 = np.roll(co, -1, axis=0)[:m]
    u = np.linspace(0.0, 1.0, segments, endpoint=False)
    iu = 1.0 - u
    a = (iu ** 3)[None, :, None]
    b = (3.0 * u * iu * iu)[None, :, None]
    c = (3.0 * u * u * iu)[None, :, None]
    d = (u ** 3)[None, :, None]
    pts = (a * p0[:, None] + b * p1[:, None] + c * p2[:, None] + d * p3[:, None]).reshape(-1, 3)
    end = co[:1] if cyclic else co[-1:]
    return np.vstack((pts, end)), np.arange(m + 1) * segments


def _cumlen(pts):
    return np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))))


def _place(pts, s, t):
    """Positions at normalized arc length t along a sampled polyline."""
    total = s[-1]
    if total <= 1e-12 or len(pts) < 2:
        return np.repeat(pts[:1], len(t), axis=0)
    target = np.clip(t, 0.0, 1.0) * total
    i = np.clip(np.searchsorted(s, target, side="right") - 1, 0, len(s) - 2)
    seg = s[i + 1] - s[i]
    safe = np.where(seg > 1e-12, seg, 1.0)
    f = np.where(seg > 1e-12, (target - s[i]) / safe, 0.0)
    return pts[i] + (pts[i + 1] - pts[i]) * f[:, None]


def _anchor_arc(s, anchor_idx):
    if s[-1] <= 1e-12:
        return np.linspace(0.0, 1.0, len(anchor_idx))
    return s[anchor_idx] / s[-1]


def _ensure_free_handles(spline):
    for bp in spline.bezier_points:
        if bp.handle_left_type != 'FREE':
            bp.handle_left_type = 'FREE'
        if bp.handle_right_type != 'FREE':
            bp.handle_right_type = 'FREE'


def _write_mesh(target, idx_parts, pos_parts):
    mesh = target.data
    n = len(mesh.vertices)
    idx = np.concatenate(idx_parts)
    pos = np.concatenate(pos_parts)
    valid = (idx >= 0) & (idx < n)
    idx, pos = idx[valid], pos[valid]
    if not len(idx):
        return False
    inv3, invt = _mat(target.matrix_world.inverted())
    local = _xf(pos, inv3, invt).astype(np.float32)
    co = np.empty(n * 3, dtype=np.float32)
    mesh.vertices.foreach_get("co", co)
    co = co.reshape(n, 3)
    if np.allclose(co[idx], local, atol=MESH_TOL, rtol=0.0):
        return False
    co[idx] = local
    mesh.vertices.foreach_set("co", co.ravel())
    mesh.update_tag()
    return True


# ---------------------------------------------------------------------------
# Structural reconcile (F / closing / reversing / undo)
# ---------------------------------------------------------------------------

def _orient(a, b):
    """1 if anchor sequences are equal, -1 if reversed, 0 otherwise."""
    if a.shape != b.shape:
        return 0
    if np.allclose(a, b, atol=ANCHOR_TOL, rtol=0.0):
        return 1
    if np.allclose(a, b[::-1], atol=ANCHOR_TOL, rtol=0.0):
        return -1
    return 0


def _matches_exactly(snaps, cur):
    if len(snaps) != len(cur):
        return False
    for snap, c in zip(snaps, cur):
        if snap is None or snap.cyclic != c.cyclic:
            return False
        if _orient(c.anchors32.astype(np.float64), snap.anchors) != 1:
            return False
    return True


def _match_splines(snaps, cur):
    """Plan per new spline: list of (old_index, anchor_offset, direction)."""
    cur64 = [c.anchors32.astype(np.float64) for c in cur]
    used = set()
    plan = [None] * len(cur)

    # 1) unchanged / reversed / closed splines (prefer the same index)
    for j, anchors in enumerate(cur64):
        if not len(anchors):
            plan[j] = []
            continue
        order = ([j] if j < len(snaps) else []) + [i for i in range(len(snaps)) if i != j]
        for i in order:
            if i in used:
                continue
            d = _orient(anchors, snaps[i].anchors)
            if d:
                plan[j] = [(i, 0, d)]
                used.add(i)
                break

    # 2) joins: new spline = old A + old B (each possibly reversed)
    for j, anchors in enumerate(cur64):
        if plan[j] is not None:
            continue
        found = None
        for ia, sa in enumerate(snaps):
            na = len(sa.anchors)
            if ia in used or na >= len(anchors):
                continue
            da = _orient(anchors[:na], sa.anchors)
            if not da:
                continue
            for ib, sb in enumerate(snaps):
                if ib in used or ib == ia or len(sb.anchors) != len(anchors) - na:
                    continue
                db = _orient(anchors[na:], sb.anchors)
                if db:
                    found = [(ia, 0, da), (ib, na, db)]
                    break
            if found:
                break
        if found:
            plan[j] = found
            used.update(p[0] for p in found)
        else:
            plan[j] = []  # genuinely new spline: stays unbound
    return plan


def _new_anchor_arc(c, m3, mt, clamp, segments):
    if not c.bezier or len(c.anchors32) < 2:
        return None
    world = _xf(c.anchors32.astype(np.float64), m3, mt)
    hl, hr = _mio3_handles_world(world, clamp)
    pts, aidx = _sample_bezier(world, hl, hr, c.cyclic, segments)
    return _anchor_arc(_cumlen(pts), aidx)


def _push_history(st):
    if st.snaps is None or any(s is None for s in st.snaps):
        return
    st.history.append({
        "bindings": [b.copy() for b in st.bindings],
        "snaps": list(st.snaps),
        "welds": _weld_snapshot(),
    })
    del st.history[:-HISTORY_LIMIT]


def _reconcile(controller, st, cur, segments, clamp):
    # Undo / redo: Edit Mode undo restores the curve but not object ID properties.
    for k in range(len(st.history) - 1, -1, -1):
        entry = st.history[k]
        if _matches_exactly(entry["snaps"], cur):
            del st.history[k]
            _push_history(st)
            st.bindings = [b.copy() for b in entry["bindings"]]
            st.snaps = list(entry["snaps"])
            st.raw = _write_bindings(controller, st.bindings)
            _set_weld_snapshot(entry["welds"])
            _log(f"RECONCILE: {controller.name!r} restored structure from history (undo/redo)")
            return True

    plan = _match_splines(st.snaps, cur)
    m3, mt = _mat(controller.matrix_world)
    new_bindings = []
    point_map = {}

    for j, pieces in enumerate(plan):
        c = cur[j]
        arc_new = _new_anchor_arc(c, m3, mt, clamp, segments) if pieces else None
        verts_parts, t_parts = [], []
        for i, offset, direction in pieces:
            old = st.bindings[i]
            snap = st.snaps[i]
            n_i = len(snap.anchors)
            for k in range(n_i):
                point_map[(i, k)] = (j, offset + (k if direction > 0 else n_i - 1 - k))
            if not len(old.verts):
                continue
            verts, ts = old.verts, old.t
            if direction < 0:
                verts, ts = verts[::-1], 1.0 - ts[::-1]
            if snap.arc is not None and arc_new is not None:
                src = snap.arc[:n_i]
                if direction < 0:
                    src = 1.0 - src[::-1]
                ts = np.interp(ts, src, arc_new[offset:offset + n_i])
            verts_parts.append(verts)
            t_parts.append(ts)

        if verts_parts:
            verts = np.concatenate(verts_parts)
            ts = np.concatenate(t_parts)
            _, first = np.unique(verts, return_index=True)  # shared joint vertex once
            keep = np.sort(first)
            verts, ts = verts[keep], ts[keep]
            order = np.argsort(ts, kind="stable")
            new_bindings.append(Binding(verts[order], ts[order], c.cyclic))
        else:
            new_bindings.append(Binding(closed=c.cyclic))

    _push_history(st)
    st.bindings = new_bindings
    st.snaps = [None] * len(cur)
    st.frame = None
    st.raw = _write_bindings(controller, new_bindings)
    _remap_welds(controller, point_map)
    _log(f"RECONCILE: {controller.name!r} plan={plan}")
    return True


def _remap_welds_in_place(controller, st, cur):
    """Point count changed inside splines (subdivide/extrude/delete point)."""
    u = controller.get(OBJECT_UUID_KEY)
    if not u or not any(m[0] == u for mem in _weld_groups().values() for m in mem):
        return
    point_map, dirty = {}, False
    for i, (snap, c) in enumerate(zip(st.snaps, cur)):
        n_new = len(c.anchors32)
        if snap is None or len(snap.anchors) == n_new:
            for k in range(n_new):
                point_map[(i, k)] = (i, k)
            continue
        dirty = True
        new = c.anchors32.astype(np.float64)
        if not n_new:
            continue
        dist = np.linalg.norm(snap.anchors[:, None, :] - new[None, :, :], axis=2)
        for k in range(len(snap.anchors)):
            j = int(np.argmin(dist[k]))
            if dist[k, j] <= ANCHOR_TOL:
                point_map[(i, k)] = (i, j)
    if dirty:
        _remap_welds(controller, point_map)


def _ensure_structure(controller, st, cur, segments, clamp):
    if st.snaps is None:
        if len(st.bindings) != len(cur):
            if not st.bindings:
                st.bindings = [Binding() for _ in cur]
            else:
                return _broken(controller, st, f"splines={len(cur)}, bindings={len(st.bindings)}, no snapshot")
        st.snaps = [None] * len(cur)
        return True

    structural = len(cur) != len(st.snaps) or any(
        s is not None and s.cyclic != c.cyclic for s, c in zip(st.snaps, cur)
    )
    if not structural:
        _remap_welds_in_place(controller, st, cur)
        st.broken = False
        return True
    if any(s is None for s in st.snaps):
        return _broken(controller, st, "structure changed before the first evaluation")
    if _reconcile(controller, st, cur, segments, clamp):
        st.broken = False
        return True
    return _broken(controller, st, "could not match splines to bindings")


def _broken(controller, st, reason):
    if not st.broken:
        st.broken = True
        print(f"[Mio3 Persistent] '{controller.name}': {reason}. Live sync paused.")
        _log(f"STRUCTURAL BREAK: controller={controller.name!r}, reason={reason}")
    return False


def _controller_params(controller):
    segments = max(2, int(controller.get("mio3p_segments", 10)))
    clamp = float(controller.get("mio3p_clamp", 1.2))
    return segments, clamp


def _prepare(controller):
    """Bring bindings/welds in line with the current spline structure."""
    if peek_target(controller) is None:
        return
    segments, clamp = _controller_params(controller)
    _ensure_structure(controller, _get_state(controller), _read_structure(controller.data), segments, clamp)


# ---------------------------------------------------------------------------
# Sync
# ---------------------------------------------------------------------------

def _sync(controller, force=False, log=False):
    if not is_controller(controller):
        return False
    if not force and not controller.get("mio3p_live", True):
        return False
    target = peek_target(controller)
    if target is None or target.mode == 'EDIT':
        return False
    if not _topology_ok(controller, target):
        return False

    curve = controller.data
    st = _get_state(controller)
    segments, clamp = _controller_params(controller)
    if curve.resolution_u != segments:
        curve.resolution_u = segments

    cur = _read_structure(curve)
    if not _ensure_structure(controller, st, cur, segments, clamp):
        return False

    m3, mt = _mat(controller.matrix_world)
    inv3, invt = _mat(controller.matrix_world.inverted())
    frame = (segments, round(clamp, 6), m3.tobytes(), mt.tobytes(),
             np.array(target.matrix_world, dtype=np.float64).tobytes())
    if frame != st.frame:
        st.frame = frame
        force = True

    idx_parts, pos_parts = [], []
    handles_changed = False
    evaluated = 0

    for i, (spline, c) in enumerate(zip(curve.splines, cur)):
        binding = st.bindings[i]
        snap = st.snaps[i]
        n = len(c.anchors32)
        cyc = b"\x01" if c.cyclic else b"\x00"

        if c.bezier:
            if n < 2:
                continue
            bps = spline.bezier_points
            hl32 = _get_vec(bps, "handle_left", n)
            hr32 = _get_vec(bps, "handle_right", n)
            key = c.anchors32.tobytes() + hl32.tobytes() + hr32.tobytes() + cyc
            if not force and snap is not None and snap.key == key:
                continue

            world = _xf(c.anchors32.astype(np.float64), m3, mt)
            hlw, hrw = _mio3_handles_world(world, clamp)
            new_hl = _xf(hlw, inv3, invt).astype(np.float32)
            new_hr = _xf(hrw, inv3, invt).astype(np.float32)
            if snap is None or len(snap.anchors) != n:
                _ensure_free_handles(spline)
            if not (np.allclose(hl32, new_hl, atol=HANDLE_TOL, rtol=0.0)
                    and np.allclose(hr32, new_hr, atol=HANDLE_TOL, rtol=0.0)):
                bps.foreach_set("handle_left", new_hl.ravel())
                bps.foreach_set("handle_right", new_hr.ravel())
                hl32, hr32 = new_hl, new_hr
                handles_changed = True
            key = c.anchors32.tobytes() + hl32.tobytes() + hr32.tobytes() + cyc

            pts, aidx = _sample_bezier(world, hlw, hrw, c.cyclic, segments)
            s = _cumlen(pts)
            st.snaps[i] = _Snap(c.anchors32.astype(np.float64), c.cyclic, _anchor_arc(s, aidx), key)
            if len(binding.verts):
                idx_parts.append(binding.verts)
                pos_parts.append(_place(pts, s, binding.t))
        else:
            key = c.anchors32.tobytes() + cyc
            if not force and snap is not None and snap.key == key:
                continue
            st.snaps[i] = _Snap(c.anchors32.astype(np.float64), c.cyclic, None, key)
            if len(binding.verts) and n >= 2:
                world = _xf(c.anchors32.astype(np.float64), m3, mt)
                positions = spline_math.place_vertices_on_spline(
                    [Vector(p) for p in world],
                    [{"t": float(x)} for x in binding.t],
                    segments=segments, is_closed=binding.closed, clamp=clamp,
                )
                idx_parts.append(binding.verts)
                pos_parts.append(np.array([tuple(p) for p in positions], dtype=np.float64))
        evaluated += 1

    if handles_changed:
        curve.update_tag()
    mesh_changed = _write_mesh(target, idx_parts, pos_parts) if idx_parts else False

    if log and evaluated:
        _log(f"SYNC: {controller.name!r} splines_evaluated={evaluated}/{len(cur)}, "
             f"verts={sum(len(p) for p in idx_parts)}, handles_changed={handles_changed}, "
             f"mesh_changed={mesh_changed}")
    return True


def sync_controller(controller, force=False):
    """Public entry point (operators, UI)."""
    with guarded():
        return _sync(controller, force=force, log=_log_enabled())


def sync_all_for_target(target):
    with guarded():
        for controller in controllers_for_target(target):
            _sync(controller, force=True)


# ---------------------------------------------------------------------------
# Welds (in-memory, persisted only on structural changes)
# ---------------------------------------------------------------------------

_welds = None        # {group_id: [(object_uuid, spline_index, point_index), ...]}
_weld_last = {}      # member -> last seen world position (Vector)


def _reset_welds():
    global _welds
    _welds = None
    _weld_last.clear()


def _weld_groups():
    global _welds
    if _welds is not None:
        return _welds
    _welds = {}
    for controller in _index().controllers:
        raw = controller.get(WELD_GROUPS_KEY)
        if not raw:
            continue
        try:
            groups = json.loads(raw)
        except Exception:
            continue
        for group in groups if isinstance(groups, list) else ():
            gid = str(group.get("id", "")) if isinstance(group, dict) else ""
            members = group.get("members") if gid else None
            if not isinstance(members, list) or gid in _welds:
                continue
            parsed = []
            for m in members:
                try:
                    key = (str(m["object_uuid"]), int(m["spline_index"]), int(m["point_index"]))
                except Exception:
                    continue
                if key not in parsed:
                    parsed.append(key)
            if len(parsed) >= 2:
                _welds[gid] = parsed
    return _welds


def _persist_welds(affected_uuids):
    per_object = {u: [] for u in affected_uuids if u}
    for gid, members in _weld_groups().items():
        payload = {"id": gid, "members": [
            {"object_uuid": u, "spline_index": s, "point_index": p} for u, s, p in members
        ]}
        for u in {m[0] for m in members}:
            if u in per_object:
                per_object[u].append(payload)
    for u, groups in per_object.items():
        obj = find_by_uuid(u)
        if not is_controller(obj):
            continue
        if groups:
            obj[WELD_GROUPS_KEY] = json.dumps(groups, separators=(",", ":"))
        elif WELD_GROUPS_KEY in obj:
            del obj[WELD_GROUPS_KEY]


def _weld_snapshot():
    return {gid: list(members) for gid, members in _weld_groups().items()}


def _set_weld_snapshot(snapshot):
    global _welds
    affected = {m[0] for mem in _weld_groups().values() for m in mem}
    affected |= {m[0] for mem in snapshot.values() for m in mem}
    _welds = {gid: list(members) for gid, members in snapshot.items()}
    _weld_last.clear()
    _persist_welds(affected)


def _remap_welds(controller, point_map):
    u = controller.get(OBJECT_UUID_KEY)
    if not u:
        return
    groups = _weld_groups()
    affected, changed = set(), False
    for gid in list(groups):
        members = groups[gid]
        if not any(m[0] == u for m in members):
            continue
        changed = True
        affected.update(m[0] for m in members)
        new_members = []
        for m in members:
            if m[0] == u:
                target = point_map.get((m[1], m[2]))
                if target is None:
                    continue
                m = (u, target[0], target[1])
            if m not in new_members:
                new_members.append(m)
        if len(new_members) >= 2:
            groups[gid] = new_members
        else:
            del groups[gid]
    if changed:
        for key in [k for k in _weld_last if k[0] == u]:
            del _weld_last[key]
        _persist_welds(affected)


def _point_world(obj, spline_index, point_index):
    try:
        spline = obj.data.splines[spline_index]
        if spline.type != 'BEZIER':
            return None
        return obj.matrix_world @ spline.bezier_points[point_index].co
    except (IndexError, ReferenceError, AttributeError):
        return None


def _move_anchor_world(obj, spline_index, point_index, world):
    try:
        bp = obj.data.splines[spline_index].bezier_points[point_index]
    except (IndexError, ReferenceError):
        return False
    local = obj.matrix_world.inverted() @ Vector(world)
    delta = local - bp.co
    if delta.length_squared <= 1e-16:
        return False
    bp.co = local
    bp.handle_left = bp.handle_left + delta
    bp.handle_right = bp.handle_right + delta
    return True


def _propagate_welds(changed_uuids):
    touched = {}
    for members in _weld_groups().values():
        if not any(m[0] in changed_uuids for m in members):
            continue
        resolved, best = [], None
        for m in members:
            obj = find_by_uuid(m[0])
            if not is_controller(obj):
                continue
            world = _point_world(obj, m[1], m[2])
            if world is None:
                continue
            resolved.append((m, obj, world))
            last = _weld_last.get(m)
            if last is None:
                continue
            dist = (world - last).length_squared
            if dist > WELD_TOL_SQ and (best is None or dist > best[0]):
                best = (dist, world)
        if best is None:
            for m, _obj, world in resolved:
                _weld_last.setdefault(m, world.copy())
            continue
        source = best[1]
        for m, obj, world in resolved:
            if (world - source).length_squared > WELD_TOL_SQ:
                if _move_anchor_world(obj, m[1], m[2], source):
                    obj.data.update_tag()
                    touched[obj.as_pointer()] = obj
            _weld_last[m] = source.copy()
    return touched


def selected_controller_points(context):
    objects = getattr(context, "objects_in_mode", None)
    if objects is None:
        objects = getattr(context, "selected_objects", ())
    result = []
    for controller in objects or ():
        if not is_controller(controller) or controller.mode != 'EDIT':
            continue
        mw = controller.matrix_world
        for si, spline in enumerate(controller.data.splines):
            if spline.type != 'BEZIER':
                continue
            n = len(spline.bezier_points)
            if not n:
                continue
            sel = np.zeros(n, dtype=bool)
            spline.bezier_points.foreach_get("select_control_point", sel)
            for pi in np.flatnonzero(sel):
                pi = int(pi)
                result.append({
                    "controller": controller,
                    "spline_index": si,
                    "point_index": pi,
                    "world": mw @ spline.bezier_points[pi].co,
                })
    return result


def can_weld_selected_points(context):
    return len(selected_controller_points(context)) >= 2


def welded_members_for_controller(controller):
    if not is_controller(controller):
        return []
    u = controller.get(OBJECT_UUID_KEY)
    if not u:
        return []
    entries = []
    for gid, members in _weld_groups().items():
        for mu, s, p in members:
            if mu == u and _point_world(controller, s, p) is not None:
                entries.append({"group_id": gid, "spline_index": s,
                                "point_index": p, "member_count": len(members)})
    entries.sort(key=lambda e: (e["spline_index"], e["point_index"], e["group_id"]))
    return entries


def selected_weld_group_ids(context):
    keys = set()
    for item in selected_controller_points(context):
        u = item["controller"].get(OBJECT_UUID_KEY)
        if u:
            keys.add((str(u), item["spline_index"], item["point_index"]))
    if not keys:
        return set()
    return {gid for gid, members in _weld_groups().items() if keys.intersection(members)}


def weld_selected_controller_points(context):
    selected = selected_controller_points(context)
    if len(selected) < 2:
        return False, "Select at least two Bezier control points"
    groups = _weld_groups()
    keys = {(ensure_object_uuid(it["controller"]), it["spline_index"], it["point_index"])
            for it in selected}
    absorbed = [gid for gid, members in groups.items() if keys.intersection(members)]
    merged = set(keys)
    for gid in absorbed:
        merged.update(groups[gid])

    resolved = []
    for m in merged:
        obj = find_by_uuid(m[0])
        world = _point_world(obj, m[1], m[2]) if is_controller(obj) else None
        if world is not None:
            resolved.append((m, obj, world))
    if len(resolved) < 2:
        return False, "Could not resolve enough controller points to weld"

    center = sum((r[2] for r in resolved), Vector((0.0, 0.0, 0.0))) / len(resolved)
    with guarded():
        for gid in absorbed:
            del groups[gid]
        for m, obj, _world in resolved:
            _move_anchor_world(obj, m[1], m[2], center)
            _weld_last[m] = center.copy()
        groups[uuid.uuid4().hex] = sorted(r[0] for r in resolved)
        _persist_welds({m[0] for m in merged})
        for obj in {r[1].as_pointer(): r[1] for r in resolved}.values():
            obj.data.update_tag()
            _sync(obj, force=True)
    return True, f"Welded {len(resolved)} control points"


def unweld_controller_point(object_uuid, spline_index, point_index, group_id=None):
    key = (str(object_uuid), int(spline_index), int(point_index))
    groups = _weld_groups()
    affected, done = set(), False
    for gid in list(groups):
        members = groups[gid]
        if key not in members or (group_id and gid != str(group_id)):
            continue
        done = True
        affected.update(m[0] for m in members)
        rest = [m for m in members if m != key]
        if len(rest) >= 2:
            groups[gid] = rest
        else:
            del groups[gid]
    if not done:
        return False, "This point is not welded anymore"
    _weld_last.pop(key, None)
    _persist_welds(affected)
    return True, "Point unwelded"


# Compatibility with code that used the old dict-based weld API (e.g. merge-into-group)
def read_weld_groups_compat():
    return [{"id": gid, "members": [
        {"object_uuid": u, "spline_index": s, "point_index": p} for u, s, p in members
    ]} for gid, members in _weld_groups().items()]


def write_weld_groups_compat(groups, affected_uuids):
    global _welds
    _welds = None
    current = _weld_groups()
    current.clear()
    for group in groups:
        members = []
        for m in group.get("members", []):
            try:
                key = (str(m["object_uuid"]), int(m["spline_index"]), int(m["point_index"]))
            except Exception:
                continue
            if key not in members:
                members.append(key)
        if group.get("id") and len(members) >= 2:
            current[str(group["id"])] = members
    _weld_last.clear()
    _persist_welds(set(affected_uuids) | {m[0] for mem in current.values() for m in mem})


# ---------------------------------------------------------------------------
# Handlers
# ---------------------------------------------------------------------------

@persistent
def depsgraph_handler(scene, depsgraph):
    if is_guarded():
        return
    try:
        changed = {}
        by_curve = None
        for update in depsgraph.updates:
            if not (update.is_updated_geometry or update.is_updated_transform):
                continue
            id_data = update.id
            if isinstance(id_data, bpy.types.Object):
                obj = id_data.original
                if is_controller(obj):
                    changed[obj.as_pointer()] = obj
            elif isinstance(id_data, bpy.types.Curve):
                if by_curve is None:
                    by_curve = _index().by_curve
                for obj in by_curve.get(id_data.original.as_pointer(), ()):
                    changed[obj.as_pointer()] = obj
        if not changed:
            return

        with guarded():
            if _index().duplicates:
                _fix_duplicate_uuids()
            log = _log_enabled()
            controllers = list(changed.values())
            for controller in controllers:
                _prepare(controller)  # structure first, so weld indices are valid
            if _weld_groups():
                uuids = {c.get(OBJECT_UUID_KEY) for c in controllers}
                uuids.discard(None)
                changed.update(_propagate_welds(uuids))
            for controller in changed.values():
                _sync(controller, log=log)
    except Exception as exc:
        _log("DEPSGRAPH HANDLER ERROR", exc)
        print(f"[Mio3 Persistent] depsgraph handler error: {exc}")


def _reset_all():
    _states.clear()
    _topology_warned.clear()
    _reset_welds()
    invalidate_index()


@persistent
def load_pre_handler(*_args):
    _reset_all()


@persistent
def restore_links_after_load(*_args):
    _reset_all()
    restored = unresolved = 0
    with guarded():
        _fix_duplicate_uuids()
        for controller in list(_index().controllers):
            ensure_object_uuid(controller)
            target = resolve_target(controller)
            if target is None:
                unresolved += 1
                print(f"[Mio3 Persistent] Cannot restore '{controller.name}': "
                      f"target mesh '{controller.get(TARGET_TAG, '')}' was not found.")
                continue
            if _sync(controller, force=True):
                restored += 1
    _log(f"LOAD RESTORE: restored={restored}, unresolved={unresolved}")


@persistent
def undo_redo_post(*_args):
    invalidate_index()
    global _welds
    _welds = None  # global undo may have restored weld properties
    for controller in _index().controllers:
        key = _state_key(controller)
        st = _states.get(key)
        if st is not None and st.raw != controller.get(SPLINE_BINDINGS_KEY, ""):
            _states.pop(key, None)  # global undo restored bindings: reload them


# ---------------------------------------------------------------------------
# F (Make Segment) for controllers
# ---------------------------------------------------------------------------

class MIO3P_OT_make_segment(bpy.types.Operator):
    """Join exactly two selected endpoint anchors and keep the mesh bindings"""
    bl_idname = "mio3p.make_segment"
    bl_label = "Make Segment (Mio3 Controller)"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return is_controller(context.edit_object)

    def execute(self, context):
        obj = context.edit_object
        ends, stray = [], 0
        for si, spline in enumerate(obj.data.splines):
            if spline.type != 'BEZIER':
                continue
            n = len(spline.bezier_points)
            if not n:
                continue
            sel = np.zeros(n, dtype=bool)
            spline.bezier_points.foreach_get("select_control_point", sel)
            for pi in np.flatnonzero(sel):
                pi = int(pi)
                if not spline.use_cyclic_u and pi in (0, n - 1):
                    ends.append((si, pi))
                else:
                    stray += 1
        if len(ends) != 2 or stray:
            self.report({'WARNING'}, "Select exactly two endpoint anchors of open splines")
            return {'CANCELLED'}

        # Make the native selection exactly what the user sees: two anchors,
        # no hidden handle selection, nothing selected in other edit objects.
        for other in getattr(context, "objects_in_mode", None) or (obj,):
            if other.type != 'CURVE':
                continue
            for spline in other.data.splines:
                if spline.type == 'BEZIER':
                    zeros = np.zeros(len(spline.bezier_points), dtype=bool)
                    for attr in ("select_control_point", "select_left_handle", "select_right_handle"):
                        spline.bezier_points.foreach_set(attr, zeros)
                else:
                    spline.points.foreach_set("select", np.zeros(len(spline.points), dtype=bool))
            other.data.update_tag()
        for si, pi in ends:
            bp = obj.data.splines[si].bezier_points[pi]
            bp.select_control_point = True
            bp.select_left_handle = True
            bp.select_right_handle = True

        with guarded():
            result = bpy.ops.curve.make_segment()
        if 'FINISHED' not in result:
            return {'CANCELLED'}
        sync_controller(obj, force=True)  # reconcile bindings + welds immediately
        return {'FINISHED'}


_keymap_items = []


def register():
    bpy.utils.register_class(MIO3P_OT_make_segment)
    kc = bpy.context.window_manager.keyconfigs.addon
    if kc:
        km = kc.keymaps.new(name="Curve", space_type='EMPTY')
        kmi = km.keymap_items.new(MIO3P_OT_make_segment.bl_idname, 'F', 'PRESS')
        _keymap_items.append((km, kmi))
    for handlers, fn in ((bpy.app.handlers.undo_post, undo_redo_post),
                         (bpy.app.handlers.redo_post, undo_redo_post),
                         (bpy.app.handlers.load_pre, load_pre_handler)):
        if fn not in handlers:
            handlers.append(fn)


def unregister():
    for km, kmi in _keymap_items:
        try:
            km.keymap_items.remove(kmi)
        except Exception:
            pass
    _keymap_items.clear()
    for handlers, fn in ((bpy.app.handlers.undo_post, undo_redo_post),
                         (bpy.app.handlers.redo_post, undo_redo_post),
                         (bpy.app.handlers.load_pre, load_pre_handler)):
        if fn in handlers:
            handlers.remove(fn)
    bpy.utils.unregister_class(MIO3P_OT_make_segment)
    _reset_all()
```

### 2. Changes in `core.py`

**Delete** these from `core.py`:

- **Globals:** `_updating`, `_last_sync_fingerprint`, `_structurally_broken`, `_topology_warned`.
- **Lookup and bindings:** `_is_controller`, `_ensure_object_uuid`, `_resolve_target`, `controllers_for_target`, `_peek_target`, `controllers_for_controller`, `_update_bezier_handles_from_anchors`, `_controller_fingerprint`, `_store_target_vert_count`, `_target_topology_ok`, `_mark_structural_break`, `_clear_structural_break`, `_load_spline_bindings`, `_store_spline_bindings`, `_store_binding`.
- **Welds:** the whole "Welded controller points" section.
- **Sync and handlers:** `sync_controller`, `sync_all_for_target`, `_depsgraph_handler`, `_restore_links_after_load`.

Keep `debug_log` and the logging code, `_get_spline_control_points_world`, `_append_bezier_spline`, `_preference_bool`, and all operators, UI and overlay code.

**Add** this right after `from . import spline_math`:

```python
from .runtime import (
    is_controller as _is_controller,
    ensure_object_uuid as _ensure_object_uuid,
    resolve_target as _resolve_target,
    peek_target as _peek_target,
    controllers_for_target,
    controllers_for_controller,
    load_spline_bindings as _load_spline_bindings,
    store_spline_bindings as _store_spline_bindings,
    store_binding as _store_binding,
    store_target_vert_count as _store_target_vert_count,
    drop_state as _clear_structural_break,
    selected_controller_points,
    can_weld_selected_points,
    welded_members_for_controller,
    unweld_controller_point,
    selected_weld_group_ids,
    weld_selected_controller_points,
    read_weld_groups_compat as _read_weld_groups,
    write_weld_groups_compat as _write_weld_groups,
    sync_controller,
    sync_all_for_target,
    depsgraph_handler as _depsgraph_handler,
    restore_links_after_load as _restore_links_after_load,
    guarded,
    invalidate_index,
)
```

Then search `core.py` for leftovers:

- **Every `global _updating` / `_updating = True … finally: _updating = False`:** replace with `with guarded():`. This probably appears in the Alt+S modal and the merge-into-group operator; I couldn't see them.
- **`_last_sync_fingerprint.pop(...)`:** replace with `_clear_structural_break(obj)`.
- **After creating or deleting controllers** (Create from Selection, Create Group, merging into a group): call `invalidate_index()`.
- **The `controller["mio3p_live"] = False` line:** it isn't needed anymore. A broken controller now pauses only temporarily and recovers by itself when the structure matches again.

### 3. `__init__.py`

I couldn't see it. Add `runtime.register()` at the end of `register()` and `runtime.unregister()` at the start of `unregister()`:

```python
from . import runtime

# at the end of register():
    runtime.register()

# at the start of unregister():
    runtime.unregister()
```

The old handler registration can stay as it is, because `core._depsgraph_handler` and `core._restore_links_after_load` now point to the new functions.

### 4. The assumption you need to check

I couldn't see `spline_math.py`, so I assumed that `params[i]["t"]` is a **normalized arc length from 0 to 1** along the evaluated path. Bezier sampling and vertex placement are now done in numpy (`_sample_bezier`, `_place`) instead of `calc_bezier_spline_points_from_handles` and `place_vertices_on_polyline`. The Mio3 handles still come from `spline_math.calc_bezier_handles`, unchanged.

**Quick check:** on an existing file, enable Live Link and press Sync Mesh Now without moving anything. If the mesh doesn't move, the assumption holds. If vertices shift, `t` means something else there. In that case, inside `_sync` replace `_place(pts, s, binding.t)` with a call to `spline_math.place_vertices_on_polyline` and tell me what `t` means there.

## Limitations

- After F, the two joined endpoints stay as two anchors in one spline, joined by a zero-length segment (that's how Blender's Make Segment works). If they were welded to each other, the weld stays and is harmless.
- If you delete a segment in the middle of a spline (a split), the resulting pieces become unbound. They don't break the other splines, but their vertices are no longer driven.
- Controllers that were already broken in the current file (splines ≠ bindings, saved with the old version) can't be matched automatically. Recreate them once.
- Speed-ups are expected from the changes above but not measured. Run your test from the log (9 splines, about 130 vertices) and compare with logging turned off, because writing the log is also slow.

**Test checklist:** F between two splines of one controller; F on the two ends of one spline (closing it); joining with reversed direction; Ctrl+Z / Ctrl+Shift+Z after F; F with welded endpoints; subdividing a welded spline; Shift+D on a controller; saving and reopening the `.blend`.