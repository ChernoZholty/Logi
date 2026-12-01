# SPDX-License-Identifier: GPL-3.0-or-later
"""
Mio3 Flex Persistent Curves — clean bridge.

Creates independent native Curve objects for edge loops.
Each curve has its own resolution (segments) and can be edited
at any time in Edit Mode. Mesh is updated via the same spline
algorithm used by Mio3 Flex.
"""

import bpy
import bmesh
import json
import math
import uuid
import os
import traceback
from datetime import datetime
from mathutils import Vector
from bpy.app.handlers import persistent
from bpy.types import Operator, PropertyGroup
from bpy.props import (
    BoolProperty,
    IntProperty,
    FloatProperty,
    PointerProperty,
    StringProperty,
)

from . import spline_math

CONTROLLER_TAG = "mio3p_controller"
TARGET_TAG = "mio3p_target"
TARGET_UUID_KEY = "mio3p_target_uuid"
OBJECT_UUID_KEY = "mio3p_object_uuid"
VERT_INDICES_KEY = "mio3p_vert_indices"
PARAMS_KEY = "mio3p_params"
IS_CLOSED_KEY = "mio3p_is_closed"
GROUP_ID_KEY = "mio3p_group_id"
SPLINE_BINDINGS_KEY = "mio3p_spline_bindings"
WELD_GROUPS_KEY = "mio3p_weld_groups"

_handlers_registered = False
_updating = False  # re-entrancy guard
_viewport_draw_handle = None
_viewport_overlay_error_signature = None
_viewport_overlay_draw_logged = False
_viewport_handle_display_states = {}
# Cache last successful sync fingerprint per controller to avoid redundant work.
_last_sync_fingerprint = {}
# Controllers whose spline structure no longer matches bindings (e.g. after F/make_segment).
_structurally_broken = set()
# One-shot topology mismatch notices so the log is not flooded.
_topology_warned = set()


def _debug_log_path():
    return os.path.join(bpy.app.tempdir or os.path.expanduser("~"), "mio3_flex_persistent_curves_debug.log")


def _debug_logging_enabled():
    """Read the persistent user preference (not a per-.blend Scene setting)."""
    try:
        addon_id = __package__
        addon = bpy.context.preferences.addons.get(addon_id)
        return bool(addon and getattr(addon.preferences, "debug_log_enabled", False))
    except Exception:
        return False


def debug_log(message, exc=None):
    """Append diagnostics only when enabled in Preferences > Add-ons."""
    try:
        if not _debug_logging_enabled():
            return
        with open(_debug_log_path(), "a", encoding="utf-8") as f:
            f.write(f"[{datetime.now().isoformat(timespec='seconds')}] {message}\n")
            if exc is not None:
                f.write("".join(traceback.format_exception(type(exc), exc, exc.__traceback__)))
                f.write("\n")
    except Exception:
        # Diagnostics must never break the add-on itself.
        pass


def clear_debug_log():
    try:
        with open(_debug_log_path(), "w", encoding="utf-8") as f:
            f.write("Mio3 Flex Persistent Curves diagnostic log\n")
            f.write(f"Blender: {bpy.app.version_string}\n")
            f.write(f"Addon version: 1.1.19\n\n")
    except Exception:
        pass


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _is_controller(obj):
    return obj is not None and obj.type == 'CURVE' and obj.get(CONTROLLER_TAG, False)


def _ensure_object_uuid(obj):
    """Return a stable ID for an object, stored inside the .blend file."""
    if obj is None:
        return None
    value = obj.get(OBJECT_UUID_KEY)
    if not value:
        value = uuid.uuid4().hex
        obj[OBJECT_UUID_KEY] = value
    return str(value)


def _resolve_target(controller):
    """Resolve a controller's mesh link, preferring its persistent UUID."""
    if not _is_controller(controller):
        return None

    target_uuid = controller.get(TARGET_UUID_KEY)
    if target_uuid:
        for candidate in bpy.data.objects:
            if candidate.type == 'MESH' and candidate.get(OBJECT_UUID_KEY) == target_uuid:
                # Keep the legacy name field in sync for older addon versions/UI.
                if controller.get(TARGET_TAG) != candidate.name:
                    controller[TARGET_TAG] = candidate.name
                return candidate

    # Migrate links created by versions that stored only the object name.
    target_name = controller.get(TARGET_TAG)
    target = bpy.data.objects.get(target_name) if target_name else None
    if target is not None and target.type == 'MESH':
        controller[TARGET_UUID_KEY] = _ensure_object_uuid(target)
        return target
    return None


def controllers_for_target(target):
    """Return linked controllers without mutating Blender data.

    This function is also called from Panel.draw()/poll callbacks, where Blender
    forbids writing custom properties to ID datablocks. UUID creation and legacy
    link migration therefore belong to creation/load/update operators, never here.
    """
    if target is None:
        return []

    # Read only: a mesh without an UUID is still matched through its legacy name.
    target_uuid = target.get(OBJECT_UUID_KEY)
    target_name = target.name
    result = []

    for controller in bpy.data.objects:
        if not _is_controller(controller):
            continue

        controller_uuid = controller.get(TARGET_UUID_KEY)
        controller_name = controller.get(TARGET_TAG)

        if target_uuid and controller_uuid:
            matches = controller_uuid == target_uuid
        else:
            # Backward-compatible fallback for old name-only links. Deliberately
            # do not write UUIDs here: this function can run while drawing the UI.
            matches = controller_name == target_name

        if matches:
            result.append(controller)

    return sorted(result, key=lambda o: o.name.casefold())



def _peek_target(controller):
    """Resolve a controller target without migrating or writing any properties."""
    if not _is_controller(controller):
        return None
    target_uuid = controller.get(TARGET_UUID_KEY)
    if target_uuid:
        for candidate in bpy.data.objects:
            if candidate.type == 'MESH' and candidate.get(OBJECT_UUID_KEY) == target_uuid:
                return candidate
    target_name = controller.get(TARGET_TAG)
    target = bpy.data.objects.get(target_name) if target_name else None
    return target if target is not None and target.type == 'MESH' else None


def controllers_for_controller(controller):
    """Return controller groups sharing the same mesh target (read-only)."""
    if not _is_controller(controller):
        return []
    target = _peek_target(controller)
    if target is not None:
        return controllers_for_target(target)
    # Unlinked controllers can be grouped with other unlinked controllers.
    return sorted(
        [obj for obj in bpy.data.objects if _is_controller(obj) and _peek_target(obj) is None],
        key=lambda obj: obj.name.casefold(),
    )


def _get_spline_control_points_world(controller, spline):
    """Read one spline's control points in world space."""
    mat = controller.matrix_world
    points = []
    if spline.type == 'BEZIER':
        for bp in spline.bezier_points:
            points.append(mat @ bp.co)
    elif spline.type in {'POLY', 'NURBS'}:
        for p in spline.points:
            co = Vector(p.co[:3])
            points.append(mat @ co)
    return points


def _append_bezier_spline(curve_data, world_points, matrix_world_inv, clamp=1.2):
    """Create a native Bezier spline with the exact Mio3 Flex segment handles."""
    spline = curve_data.splines.new('BEZIER')
    spline.bezier_points.add(len(world_points) - 1)
    handles = spline_math.calc_bezier_handles(world_points, clamp)

    for i, wp in enumerate(world_points):
        bp = spline.bezier_points[i]
        local = matrix_world_inv @ Vector(wp)
        left_world, right_world = handles[i]

        bp.co = local
        # FREE is essential: Blender's AUTO/VECTOR heuristics do not reproduce
        # Mio3 Flex's independently clamped Hermite tangents.
        bp.handle_left_type = 'FREE'
        bp.handle_right_type = 'FREE'
        bp.handle_left = matrix_world_inv @ Vector(left_world)
        bp.handle_right = matrix_world_inv @ Vector(right_world)

    return spline


def _update_bezier_handles_from_anchors(controller, spline, control_points, clamp):
    """Recalculate FREE handles so the visible Bezier line stays Mio3-identical."""
    if spline.type != 'BEZIER':
        return False

    handles = spline_math.calc_bezier_handles(control_points, clamp)
    matrix_inv = controller.matrix_world.inverted()
    changed = False
    # Slightly larger epsilon avoids float noise from matrix_world round-trips
    # that otherwise rewrite handles every depsgraph tick and re-trigger sync.
    epsilon_sq = 1e-12

    if len(handles) != len(spline.bezier_points):
        debug_log(
            f"HANDLES: point-count mismatch controller={controller.name!r}, "
            f"bezier={len(spline.bezier_points)}, calculated={len(handles)}"
        )
        return False

    for bp, (left_world, right_world) in zip(spline.bezier_points, handles):
        left_local = matrix_inv @ Vector(left_world)
        right_local = matrix_inv @ Vector(right_world)

        if bp.handle_left_type != 'FREE':
            bp.handle_left_type = 'FREE'
            changed = True
        if bp.handle_right_type != 'FREE':
            bp.handle_right_type = 'FREE'
            changed = True

        if (bp.handle_left - left_local).length_squared > epsilon_sq:
            bp.handle_left = left_local
            changed = True
        if (bp.handle_right - right_local).length_squared > epsilon_sq:
            bp.handle_right = right_local
            changed = True

    if changed:
        debug_log(
            f"HANDLES UPDATED: controller={controller.name!r}, "
            f"points={len(spline.bezier_points)}, roundness={clamp:.4f}"
        )
    return changed


def _preference_bool(name, default=False):
    try:
        addon = bpy.context.preferences.addons.get(__package__)
        if addon and hasattr(addon.preferences, name):
            return bool(getattr(addon.preferences, name))
    except Exception:
        pass
    return default


def _controller_fingerprint(controller, segments, clamp):
    """Cheap fingerprint of controller geometry used to skip redundant syncs."""
    parts = [int(segments), round(float(clamp), 5), len(controller.data.splines)]
    mat = controller.matrix_world
    # Include a coarse transform sample so moving the object still syncs.
    parts.extend(round(mat[i][j], 6) for i in range(3) for j in range(4))
    for spline in controller.data.splines:
        if spline.type != 'BEZIER':
            parts.append(len(getattr(spline, "points", [])))
            continue
        parts.append(len(spline.bezier_points))
        for bp in spline.bezier_points:
            parts.extend(round(c, 6) for c in bp.co)
    return tuple(parts)


def _store_target_vert_count(controller, target):
    """Remember mesh vertex count at bind time for topology-change detection."""
    try:
        controller["mio3p_target_vert_count"] = int(len(target.data.vertices))
    except Exception:
        pass


def _target_topology_ok(controller, target):
    """Return False when the target mesh vertex count no longer matches bind-time."""
    stored = controller.get("mio3p_target_vert_count")
    if stored is None:
        return True
    try:
        current = len(target.data.vertices)
    except Exception:
        return True
    if int(stored) == int(current):
        return True
    key = controller.as_pointer()
    if key not in _topology_warned:
        _topology_warned.add(key)
        debug_log(
            f"TOPOLOGY MISMATCH: controller={controller.name!r}, target={target.name!r}, "
            f"bound_verts={stored}, current_verts={current}. "
            f"Skipping sync until the mesh topology matches again or the link is recreated."
        )
        print(
            f"[Mio3 Persistent] '{controller.name}': target mesh topology changed "
            f"(was {stored} verts, now {current}). Live sync paused for this controller."
        )
    return False


def _mark_structural_break(controller, reason):
    """Disable live sync for a controller whose spline/binding tables diverged."""
    key = controller.as_pointer()
    if key not in _structurally_broken:
        _structurally_broken.add(key)
        debug_log(f"STRUCTURAL BREAK: controller={controller.name!r}, reason={reason}")
        print(
            f"[Mio3 Persistent] '{controller.name}': {reason}. "
            f"Live sync paused. Avoid F (Make Segment) on bound controllers; "
            f"recreate the controller or Detach Link if needed."
        )
    try:
        controller["mio3p_live"] = False
    except Exception:
        pass


def _clear_structural_break(controller):
    _structurally_broken.discard(controller.as_pointer())
    _topology_warned.discard(controller.as_pointer())
    _last_sync_fingerprint.pop(controller.as_pointer(), None)


def _load_spline_bindings(controller):
    """Load per-spline bindings, migrating the original one-spline format in memory."""
    try:
        raw = controller.get(SPLINE_BINDINGS_KEY, "")
        if raw:
            bindings = json.loads(raw)
            if isinstance(bindings, list):
                return bindings
    except Exception:
        pass

    # Backward compatibility with controllers created before multi-spline support.
    try:
        indices = json.loads(controller.get(VERT_INDICES_KEY, "[]"))
        params = json.loads(controller.get(PARAMS_KEY, "[]"))
        is_closed = bool(controller.get(IS_CLOSED_KEY, False))
        if indices and len(indices) == len(params):
            return [{
                "vert_indices": indices,
                "params": params,
                "is_closed": is_closed,
            }]
    except Exception:
        pass
    return []


def _store_spline_bindings(controller, bindings):
    """Store the binding table and mirror its first entry for older addon versions."""
    clean = []
    for binding in bindings:
        clean.append({
            "vert_indices": [int(i) for i in binding.get("vert_indices", [])],
            "params": [{"t": float(p.get("t", 0.0))} for p in binding.get("params", [])],
            "is_closed": bool(binding.get("is_closed", False)),
        })

    controller[SPLINE_BINDINGS_KEY] = json.dumps(clean)
    if clean:
        first = clean[0]
        controller[VERT_INDICES_KEY] = json.dumps(first["vert_indices"])
        controller[PARAMS_KEY] = json.dumps(first["params"])
        controller[IS_CLOSED_KEY] = first["is_closed"]


def _store_binding(controller, vert_indices, params, is_closed):
    """Compatibility wrapper used when initializing a one-spline controller."""
    _store_spline_bindings(controller, [{
        "vert_indices": vert_indices,
        "params": params,
        "is_closed": is_closed,
    }])


# ---------------------------------------------------------------------------
# Welded controller points
# ---------------------------------------------------------------------------

def _point_world_position(controller, spline_index, point_index):
    """Return a Bezier anchor's world position, or None if its reference is stale."""
    try:
        spline = controller.data.splines[int(spline_index)]
        if spline.type != 'BEZIER':
            return None
        point = spline.bezier_points[int(point_index)]
        return controller.matrix_world @ point.co
    except (IndexError, TypeError, ValueError, ReferenceError):
        return None


def _resolve_weld_member(member):
    """Resolve a persisted point reference by stable controller UUID."""
    object_uuid = member.get("object_uuid")
    if not object_uuid:
        return None, None
    for controller in bpy.data.objects:
        if _is_controller(controller) and controller.get(OBJECT_UUID_KEY) == object_uuid:
            try:
                spline = controller.data.splines[int(member.get("spline_index", -1))]
                if spline.type != 'BEZIER':
                    return None, None
                point = spline.bezier_points[int(member.get("point_index", -1))]
                return controller, point
            except (IndexError, TypeError, ValueError, ReferenceError):
                return None, None
    return None, None


def _read_weld_groups():
    """Read and de-duplicate the persistent weld-group copies on controllers."""
    groups = {}
    for controller in bpy.data.objects:
        if not _is_controller(controller):
            continue
        try:
            raw = controller.get(WELD_GROUPS_KEY, "[]")
            local_groups = json.loads(raw) if raw else []
        except Exception:
            local_groups = []
        if not isinstance(local_groups, list):
            continue
        for group in local_groups:
            if not isinstance(group, dict) or not group.get("id"):
                continue
            members = group.get("members")
            if not isinstance(members, list):
                continue
            # The first valid copy is authoritative; normal writes keep every
            # participant's copy identical.
            groups.setdefault(str(group["id"]), {
                "id": str(group["id"]),
                "members": [dict(m) for m in members if isinstance(m, dict)],
            })
    return list(groups.values())


def _write_weld_groups(groups, affected_uuids):
    """Persist each group on every controller that participates in it."""
    affected_uuids = set(affected_uuids)
    per_object = {value: [] for value in affected_uuids}
    for group in groups:
        for member in group.get("members", []):
            object_uuid = member.get("object_uuid")
            if object_uuid in per_object:
                per_object[object_uuid].append(group)

    for controller in bpy.data.objects:
        if not _is_controller(controller):
            continue
        object_uuid = controller.get(OBJECT_UUID_KEY)
        if object_uuid not in affected_uuids:
            continue
        local_groups = per_object.get(object_uuid, [])
        if local_groups:
            controller[WELD_GROUPS_KEY] = json.dumps(local_groups, separators=(",", ":"))
        elif WELD_GROUPS_KEY in controller:
            del controller[WELD_GROUPS_KEY]


def selected_controller_points(context):
    """Return selected Bezier anchors from all controller objects in multi-object Edit Mode."""
    objects = getattr(context, "objects_in_mode", None)
    if objects is None:
        objects = getattr(context, "selected_objects", ())
    selected = []
    seen = set()
    for controller in objects or ():
        if not _is_controller(controller) or getattr(controller, "mode", None) != 'EDIT':
            continue
        for spline_index, spline in enumerate(controller.data.splines):
            if spline.type != 'BEZIER':
                continue
            for point_index, point in enumerate(spline.bezier_points):
                if not point.select_control_point:
                    continue
                key = (controller.as_pointer(), spline_index, point_index)
                if key in seen:
                    continue
                seen.add(key)
                selected.append({
                    "controller": controller,
                    "spline_index": spline_index,
                    "point_index": point_index,
                    "world": controller.matrix_world @ point.co,
                })
    return selected


def can_weld_selected_points(context):
    # Welding is intentionally allowed inside one controller object too:
    # separate splines (or even points on one spline) can share one anchor.
    return len(selected_controller_points(context)) >= 2


def welded_members_for_controller(controller):
    """List every persisted weld point belonging to this controller, read-only."""
    if not _is_controller(controller):
        return []
    object_uuid = controller.get(OBJECT_UUID_KEY)
    if not object_uuid:
        return []

    entries = []
    seen = set()
    for group in _read_weld_groups():
        for member in group.get("members", []):
            if member.get("object_uuid") != object_uuid:
                continue
            try:
                spline_index = int(member.get("spline_index", -1))
                point_index = int(member.get("point_index", -1))
            except (TypeError, ValueError):
                continue
            key = (str(group.get("id", "")), spline_index, point_index)
            if key in seen:
                continue
            seen.add(key)
            # Skip stale references, so the panel never offers a dead Unweld button.
            _resolved_controller, point = _resolve_weld_member(member)
            if point is None:
                continue
            entries.append({
                "group_id": str(group["id"]),
                "spline_index": spline_index,
                "point_index": point_index,
                "member_count": len(group.get("members", [])),
            })
    entries.sort(key=lambda item: (item["spline_index"], item["point_index"], item["group_id"]))
    return entries


def unweld_controller_point(object_uuid, spline_index, point_index, group_id=None):
    """Detach one anchor from its weld group; other members remain welded if possible."""
    target_key = (str(object_uuid), int(spline_index), int(point_index))
    groups = _read_weld_groups()
    rewritten = []
    affected_uuids = set()
    did_unweld = False

    for group in groups:
        members = group.get("members", [])
        has_target = any(_member_key(member) == target_key for member in members)
        if not has_target or (group_id and str(group.get("id")) != str(group_id)):
            rewritten.append(group)
            continue

        did_unweld = True
        for member in members:
            member_uuid = member.get("object_uuid")
            if member_uuid:
                affected_uuids.add(member_uuid)

        remaining = [dict(member) for member in members if _member_key(member) != target_key]
        if len(remaining) >= 2:
            rewritten.append({"id": group["id"], "members": remaining})
            for member in remaining:
                member_uuid = member.get("object_uuid")
                if member_uuid:
                    affected_uuids.add(member_uuid)
        # A group with fewer than two members is no longer a weld relation.

    if not did_unweld:
        return False, "This point is not welded anymore"

    _write_weld_groups(rewritten, affected_uuids)
    return True, "Point unwelded"


def _move_bezier_anchor_world(controller, point, world_position):
    """Move an anchor in world space while preserving its two handle offsets."""
    inverse = controller.matrix_world.inverted()
    target_local = inverse @ Vector(world_position)
    delta = target_local - point.co
    if delta.length_squared <= 1e-16:
        return False
    point.co = target_local
    point.handle_left = point.handle_left + delta
    point.handle_right = point.handle_right + delta
    return True


def _member_key(member):
    return (
        str(member.get("object_uuid", "")),
        int(member.get("spline_index", -1)),
        int(member.get("point_index", -1)),
    )


def selected_weld_group_ids(context):
    """Return weld-group IDs containing at least one currently selected anchor."""
    selected_keys = set()
    for item in selected_controller_points(context):
        controller = item["controller"]
        object_uuid = controller.get(OBJECT_UUID_KEY)
        if not object_uuid:
            continue
        selected_keys.add((
            str(object_uuid),
            int(item["spline_index"]),
            int(item["point_index"]),
        ))

    if not selected_keys:
        return set()

    selected_groups = set()
    for group in _read_weld_groups():
        group_id = str(group.get("id", ""))
        for member in group.get("members", []):
            try:
                if _member_key(member) in selected_keys:
                    selected_groups.add(group_id)
                    break
            except (TypeError, ValueError):
                continue
    return selected_groups


def weld_selected_controller_points(context):
    """Collapse selected anchors to their average and make them bidirectionally linked."""
    selected = selected_controller_points(context)
    if len(selected) < 2:
        return False, "Select at least two Bezier control points"

    # Include any pre-existing weld groups touched by this selection, so welding
    # an already-welded point into another group merges the groups cleanly.
    old_groups = _read_weld_groups()
    selected_keys = set()
    selected_members = []
    for item in selected:
        controller = item["controller"]
        object_uuid = _ensure_object_uuid(controller)
        member = {
            "object_uuid": object_uuid,
            "spline_index": item["spline_index"],
            "point_index": item["point_index"],
        }
        selected_members.append(member)
        selected_keys.add(_member_key(member))

    affected_groups = []
    unaffected_groups = []
    for group in old_groups:
        if any(_member_key(member) in selected_keys for member in group.get("members", [])):
            affected_groups.append(group)
        else:
            unaffected_groups.append(group)

    merged_members = {}
    for member in selected_members:
        merged_members[_member_key(member)] = dict(member)
    for group in affected_groups:
        for member in group.get("members", []):
            merged_members[_member_key(member)] = dict(member)

    # Discard stale point references before calculating the weld location.
    resolved = []
    for member in merged_members.values():
        controller, point = _resolve_weld_member(member)
        if controller is None or point is None:
            continue
        world = controller.matrix_world @ point.co
        resolved.append((member, controller, point, world))

    if len(resolved) < 2:
        return False, "Could not resolve enough controller points to weld"

    # The initial weld position is the centroid of the selected points and any
    # points brought in from existing weld groups.
    center = sum((entry[3] for entry in resolved), Vector((0.0, 0.0, 0.0))) / len(resolved)
    participant_uuids = {entry[0]["object_uuid"] for entry in resolved}
    for member, controller, point, _old_world in resolved:
        _move_bezier_anchor_world(controller, point, center)
        controller.data.update_tag()
        member["last_world"] = [float(center.x), float(center.y), float(center.z)]

    new_group = {
        "id": uuid.uuid4().hex,
        "members": [entry[0] for entry in resolved],
    }
    new_groups = unaffected_groups + [new_group]

    # Include former participants so their copies of merged/deleted groups are
    # rewritten or removed as appropriate.
    participant_uuids.update(
        member.get("object_uuid")
        for group in affected_groups
        for member in group.get("members", [])
        if member.get("object_uuid")
    )
    _write_weld_groups(new_groups, participant_uuids)

    # Update the linked meshes immediately; later point edits are handled by the
    # depsgraph callback below.
    controllers_to_sync = {entry[1].as_pointer(): entry[1] for entry in resolved}
    for controller in controllers_to_sync.values():
        sync_controller(controller)

    debug_log(
        f"WELD: group={new_group['id']}, members={len(resolved)}, "
        f"controllers={len(controllers_to_sync)}, center=({center.x:.5f}, {center.y:.5f}, {center.z:.5f})"
    )
    return True, f"Welded {len(resolved)} control points"


def _propagate_welds_from_controller(changed_controller):
    """If one member moved, move every other member of each affected weld group."""
    global _updating
    if not _is_controller(changed_controller):
        return set()

    changed_uuid = changed_controller.get(OBJECT_UUID_KEY)
    if not changed_uuid:
        return set()

    affected_controllers = {}
    groups = _read_weld_groups()
    changed_any = False
    _updating = True
    try:
        for group in groups:
            members = group.get("members", [])
            source_candidates = []
            for member in members:
                if member.get("object_uuid") != changed_uuid:
                    continue
                controller, point = _resolve_weld_member(member)
                if controller is None or point is None:
                    continue
                current = controller.matrix_world @ point.co
                last = member.get("last_world")
                if not isinstance(last, (list, tuple)) or len(last) != 3:
                    member["last_world"] = [float(current.x), float(current.y), float(current.z)]
                    continue
                previous = Vector((float(last[0]), float(last[1]), float(last[2])))
                distance_sq = (current - previous).length_squared
                if distance_sq > 1e-12:
                    source_candidates.append((distance_sq, member, controller, point, current))

            if not source_candidates:
                continue

            # Usually exactly one point changed. If an entire controller object
            # was transformed, all members can move together; choosing the one
            # with the largest delta still gives the same translated destination.
            _distance_sq, source_member, source_controller, source_point, source_world = max(
                source_candidates, key=lambda item: item[0]
            )

            for member in members:
                controller, point = _resolve_weld_member(member)
                if controller is None or point is None:
                    continue
                if member is not source_member:
                    _move_bezier_anchor_world(controller, point, source_world)
                    controller.data.update_tag()
                    affected_controllers[controller.as_pointer()] = controller
                member["last_world"] = [
                    float(source_world.x), float(source_world.y), float(source_world.z)
                ]
            affected_controllers[source_controller.as_pointer()] = source_controller
            changed_any = True

        if changed_any:
            uuids = {
                member.get("object_uuid")
                for group in groups
                for member in group.get("members", [])
                if member.get("object_uuid")
            }
            _write_weld_groups(groups, uuids)
    except Exception as exc:
        debug_log(f"WELD PROPAGATION ERROR: controller={changed_controller.name!r}", exc)
    finally:
        _updating = False

    return list(affected_controllers.values())


# ---------------------------------------------------------------------------
# Sync
# ---------------------------------------------------------------------------

def sync_controller(controller, force=False):
    """Sync the mesh along the exact native Bezier path shown by the controller."""
    global _updating
    if _updating and not force:
        return False

    if not _is_controller(controller):
        return False
    if not controller.get("mio3p_live", True) and not force:
        return False

    target = _resolve_target(controller)
    if target is None:
        debug_log(f"SYNC: target not resolved for controller={controller.name!r}")
        return False
    if target.mode == 'EDIT':
        # Do not fight the user while they edit the mesh itself.
        return False

    # Vertex indices are invalid after topology edits (delete/dissolve elsewhere).
    if not _target_topology_ok(controller, target):
        return False

    splines = list(controller.data.splines)
    bindings = _load_spline_bindings(controller)
    if not splines or len(splines) != len(bindings):
        _mark_structural_break(
            controller,
            f"spline/binding count mismatch (splines={len(splines)}, bindings={len(bindings)}). "
            f"This often happens after F (Make Segment) joins or splits controller curves",
        )
        return False

    # Recover if a previous structural break was fixed (e.g. user undid the join).
    _clear_structural_break(controller)

    segments = max(2, int(controller.get("mio3p_segments", 10)))
    clamp = float(controller.get("mio3p_clamp", 1.2))

    # Skip expensive work when the controller geometry has not actually changed.
    fingerprint = _controller_fingerprint(controller, segments, clamp)
    cache_key = controller.as_pointer()
    if not force and _last_sync_fingerprint.get(cache_key) == fingerprint:
        return True

    updates = []
    handles_changed = False
    mesh_changed = False

    _updating = True
    try:
        # Blender evaluates each Bezier segment with resolution_u subdivisions.
        # Match it to the same subdivision count used by the Mio3 Flex sampler.
        if controller.data.resolution_u != segments:
            controller.data.resolution_u = segments

        for spline_index, (spline, binding) in enumerate(zip(splines, bindings)):
            indices = binding.get("vert_indices", [])
            params = binding.get("params", [])
            is_closed = bool(binding.get("is_closed", False))
            if not indices or len(indices) != len(params):
                debug_log(
                    f"SYNC: invalid binding controller={controller.name!r}, "
                    f"spline={spline_index}, indices={len(indices)}, params={len(params)}"
                )
                return False

            control_points = _get_spline_control_points_world(controller, spline)
            if len(control_points) < 2:
                debug_log(
                    f"SYNC: too few control points controller={controller.name!r}, "
                    f"spline={spline_index}, points={len(control_points)}"
                )
                return False

            try:
                if spline.type == 'BEZIER' and not is_closed:
                    # First update the handles from the current anchors. This also
                    # upgrades Bezier splines created by older addon versions.
                    handles_changed |= _update_bezier_handles_from_anchors(
                        controller, spline, control_points, clamp
                    )

                    matrix_world = controller.matrix_world
                    left_handles = [
                        matrix_world @ bp.handle_left for bp in spline.bezier_points
                    ]
                    right_handles = [
                        matrix_world @ bp.handle_right for bp in spline.bezier_points
                    ]
                    path_points = spline_math.calc_bezier_spline_points_from_handles(
                        control_points,
                        left_handles,
                        right_handles,
                        segments=segments,
                    )
                    positions = spline_math.place_vertices_on_polyline(
                        path_points, params, fallback=control_points
                    )
                else:
                    # Compatibility path for any non-Bezier/legacy spline.
                    positions = spline_math.place_vertices_on_spline(
                        control_points,
                        params,
                        segments=segments,
                        is_closed=is_closed,
                        clamp=clamp,
                    )
            except Exception as exc:
                print(f"[Mio3 Persistent] spline evaluation failed: {exc}")
                debug_log(
                    f"SYNC ERROR: spline evaluation failed for {controller.name!r}, "
                    f"spline={spline_index}",
                    exc,
                )
                return False

            updates.extend(zip(indices, positions))

        if handles_changed:
            controller.data.update_tag()

        mesh = target.data
        mat_inv = target.matrix_world.inverted()
        vert_count = len(mesh.vertices)
        for idx, world_pos in updates:
            if 0 <= idx < vert_count:
                local = mat_inv @ world_pos
                if (mesh.vertices[idx].co - local).length_squared > 1e-14:
                    mesh.vertices[idx].co = local
                    mesh_changed = True

        if mesh_changed:
            mesh.update()

        _last_sync_fingerprint[cache_key] = fingerprint
        debug_log(
            f"SYNC OK: controller={controller.name!r}, target={target.name!r}, "
            f"splines={len(splines)}, vertices_updated={len(updates)}, "
            f"segments={segments}, roundness={clamp:.4f}, handles_changed={handles_changed}, "
            f"mesh_changed={mesh_changed}"
        )
        return True
    finally:
        _updating = False


def sync_all_for_target(target):
    for ctrl in controllers_for_target(target):
        sync_controller(ctrl, force=True)


# ---------------------------------------------------------------------------
# Creation
# ---------------------------------------------------------------------------

def _collection_is_in_scene(root, wanted):
    if root == wanted:
        return True
    return any(_collection_is_in_scene(child, wanted) for child in root.children)


def _get_curve_collection(context):
    """Return the selected destination collection, creating a default if needed."""
    scene = context.scene
    collection = getattr(scene, "mio3p_curve_collection", None)
    if collection is None:
        collection = bpy.data.collections.new("Mio3 Flex Curves")
        scene.collection.children.link(collection)
        scene.mio3p_curve_collection = collection
    elif not _collection_is_in_scene(scene.collection, collection):
        # A collection selected from the datablock picker may not belong to this scene.
        scene.collection.children.link(collection)
    return collection


def _link_object_exclusively(obj, collection):
    if collection not in obj.users_collection:
        collection.objects.link(obj)
    for other in list(obj.users_collection):
        if other != collection:
            other.objects.unlink(obj)


def append_target_for_mesh(mesh_obj):
    """Return the controller checked as the destination for newly-created splines."""
    for controller in controllers_for_target(mesh_obj):
        if bool(controller.get("mio3p_append_target", False)):
            return controller
    return None


def _create_controller_for_item(context, target, item, segments, clamp, collection):
    """Create a new Curve object for one prepared edge loop."""
    curve_data = bpy.data.curves.new(
        name=f"{target.name}_Flex", type='CURVE'
    )
    curve_data.dimensions = '3D'
    curve_data.resolution_u = max(2, int(segments))
    curve_data.bevel_depth = 0.0

    curve_obj = bpy.data.objects.new(curve_data.name, curve_data)
    curve_obj.matrix_world = target.matrix_world.copy()
    _link_object_exclusively(curve_obj, collection)

    _append_bezier_spline(
        curve_data, item["cps"], curve_obj.matrix_world.inverted(), clamp=clamp
    )

    curve_obj[CONTROLLER_TAG] = True
    curve_obj[TARGET_TAG] = target.name  # Legacy compatibility / readable in custom properties
    curve_obj[TARGET_UUID_KEY] = _ensure_object_uuid(target)
    curve_obj["mio3p_live"] = True
    curve_obj["mio3p_segments"] = segments
    curve_obj["mio3p_clamp"] = clamp
    _store_binding(
        curve_obj, item["vert_indices"], item["params"], False
    )
    _store_target_vert_count(curve_obj, target)
    _clear_structural_break(curve_obj)

    curve_obj.show_in_front = True
    curve_obj.display_type = 'WIRE'
    curve_obj["mio3p_append_target"] = False
    return curve_obj


def _append_item_to_controller(controller, item):
    """Append one independent Bezier spline and its vertex binding to an object."""
    inverse = controller.matrix_world.inverted()
    clamp = float(controller.get("mio3p_clamp", 1.2))
    _append_bezier_spline(controller.data, item["cps"], inverse, clamp=clamp)
    bindings = _load_spline_bindings(controller)
    bindings.append({
        "vert_indices": item["vert_indices"],
        "params": item["params"],
        "is_closed": False,
    })
    _store_spline_bindings(controller, bindings)
    target = _peek_target(controller)
    if target is not None:
        _store_target_vert_count(controller, target)
    _clear_structural_break(controller)
    return controller

def create_controllers_from_selection(context, control_num=4, segments=10, clamp=1.2):
    """Create new controller objects or append one spline per selected open loop."""
    obj = context.active_object
    if obj is None or obj.type != 'MESH' or obj.mode != 'EDIT':
        return []

    bm = bmesh.from_edit_mesh(obj.data)
    bm.verts.ensure_lookup_table()
    selected = [v for v in bm.verts if v.select]
    if not selected:
        return []

    loops = spline_math.find_edge_loops(selected)
    if not loops:
        return []

    matrix_world = obj.matrix_world.copy()

    # Collect all data while still in Edit Mode (bmesh is valid)
    prepared = []
    for loop_idx, loop in enumerate(loops):
        ordered = spline_math.order_vertices(loop)
        if len(ordered) < 3:
            continue

        is_closed = spline_math.is_closed_loop(ordered)
        # Open loops only for now
        if is_closed:
            continue

        world_co = [matrix_world @ v.co for v in ordered]
        vert_indices = [v.index for v in ordered]
        params = spline_math.calc_vertex_params(world_co, is_closed=False)

        cps = spline_math.calc_control_points(
            world_co, control_num, is_closed=False, use_density=True
        )
        if len(cps) < 2:
            continue

        prepared.append({
            "loop_idx": loop_idx,
            "world_co": world_co,
            "vert_indices": vert_indices,
            "params": params,
            "cps": cps,
        })

    if not prepared:
        return []

    # Now safe to leave Edit Mode
    bpy.ops.object.mode_set(mode='OBJECT')

    append_target = append_target_for_mesh(obj)
    created = []

    if append_target is not None and _is_controller(append_target):
        for item in prepared:
            _append_item_to_controller(append_target, item)
        created.append(append_target)
    else:
        collection = _get_curve_collection(context)
        for item in prepared:
            created.append(
                _create_controller_for_item(
                    context, obj, item, segments, clamp, collection
                )
            )

    # Select affected controller object(s) and enter Edit Mode.
    if created:
        bpy.ops.object.select_all(action='DESELECT')
        for c in created:
            c.select_set(True)
        context.view_layer.objects.active = created[0]
        bpy.ops.object.mode_set(mode='EDIT')

    return created


# ---------------------------------------------------------------------------
# Controller groups (one group = one Curve object containing many splines)
# ---------------------------------------------------------------------------

def _create_controller_group(context, target=None, template_controller=None):
    """Create an empty controller Curve object that can receive other controllers."""
    collection = _get_curve_collection(context)
    data = bpy.data.curves.new("Mio3 Flex Group", type='CURVE')
    data.dimensions = '3D'

    segments = int(template_controller.get("mio3p_segments", 10)) if template_controller else 10
    clamp = float(template_controller.get("mio3p_clamp", 1.2)) if template_controller else 1.2
    data.resolution_u = max(2, min(64, segments))

    group = bpy.data.objects.new(data.name, data)
    _link_object_exclusively(group, collection)

    if target is not None:
        group.matrix_world = target.matrix_world.copy()
    elif template_controller is not None:
        group.matrix_world = template_controller.matrix_world.copy()

    group[CONTROLLER_TAG] = True
    _ensure_object_uuid(group)
    group["mio3p_live"] = bool(template_controller.get("mio3p_live", True)) if template_controller else True
    group["mio3p_segments"] = max(2, min(64, segments))
    group["mio3p_clamp"] = max(0.1, min(3.0, clamp))
    group["mio3p_append_target"] = bool(target is not None)
    if target is not None:
        group[TARGET_TAG] = target.name
        group[TARGET_UUID_KEY] = _ensure_object_uuid(target)
        # A newly created group becomes the active append destination.
        for other in controllers_for_target(target):
            if other != group:
                other["mio3p_append_target"] = False
    group.show_in_front = True
    group.display_type = 'WIRE'
    _store_spline_bindings(group, [])
    return group


def _copy_spline_to_controller(source_obj, source_spline, target_obj):
    """Copy a spline while preserving its world-space shape under a new object transform."""
    target_data = target_obj.data
    target_inverse = target_obj.matrix_world.inverted()
    source_matrix = source_obj.matrix_world
    spline_type = source_spline.type
    new_spline = target_data.splines.new(spline_type)

    for attr in ("use_cyclic_u", "resolution_u", "use_smooth", "material_index"):
        if hasattr(source_spline, attr) and hasattr(new_spline, attr):
            try:
                setattr(new_spline, attr, getattr(source_spline, attr))
            except (AttributeError, TypeError, ValueError):
                pass

    if spline_type == 'BEZIER':
        source_points = source_spline.bezier_points
        if len(source_points) == 0:
            return new_spline
        new_spline.bezier_points.add(len(source_points) - 1)
        for source_point, target_point in zip(source_points, new_spline.bezier_points):
            target_point.handle_left_type = source_point.handle_left_type
            target_point.handle_right_type = source_point.handle_right_type
            target_point.co = target_inverse @ (source_matrix @ source_point.co)
            target_point.handle_left = target_inverse @ (source_matrix @ source_point.handle_left)
            target_point.handle_right = target_inverse @ (source_matrix @ source_point.handle_right)
            for attr in ("radius", "tilt", "weight_softbody"):
                if hasattr(source_point, attr) and hasattr(target_point, attr):
                    try:
                        setattr(target_point, attr, getattr(source_point, attr))
                    except (AttributeError, TypeError, ValueError):
                        pass
            target_point.select_control_point = False
            target_point.select_left_handle = False
            target_point.select_right_handle = False

    elif spline_type in {'POLY', 'NURBS'}:
        source_points = source_spline.points
        if len(source_points) == 0:
            return new_spline
        new_spline.points.add(len(source_points) - 1)
        for source_point, target_point in zip(source_points, new_spline.points):
            world = source_matrix @ Vector(source_point.co[:3])
            local = target_inverse @ world
            target_point.co = (local.x, local.y, local.z, float(source_point.co[3]))
            for attr in ("radius", "tilt", "weight_softbody"):
                if hasattr(source_point, attr) and hasattr(target_point, attr):
                    try:
                        setattr(target_point, attr, getattr(source_point, attr))
                    except (AttributeError, TypeError, ValueError):
                        pass
        if spline_type == 'NURBS':
            for attr in ("order_u", "use_endpoint_u", "use_bezier_u"):
                if hasattr(source_spline, attr) and hasattr(new_spline, attr):
                    try:
                        setattr(new_spline, attr, getattr(source_spline, attr))
                    except (AttributeError, TypeError, ValueError):
                        pass
    return new_spline


def merge_selected_controllers_into_group(group, selected_objects):
    """Move selected controller objects' splines into one destination controller object."""
    if not _is_controller(group):
        return False, "Destination group is not a Mio3 controller"

    sources = []
    seen = {group.as_pointer()}
    for obj in selected_objects or ():
        if not _is_controller(obj):
            continue
        pointer = obj.as_pointer()
        if pointer in seen:
            continue
        seen.add(pointer)
        sources.append(obj)

    if not sources:
        return False, "Select one or more controller objects to move into this group"

    # Every spline in a controller uses the same mesh target. Mixing distinct
    # targets in one object would make automatic mesh synchronization ambiguous.
    destination_target = _peek_target(group)
    destination_has_splines = len(group.data.splines) > 0
    source_targets = [_peek_target(source) for source in sources]

    known_targets = []
    if destination_target is not None:
        known_targets.append(destination_target)
    elif destination_has_splines:
        known_targets.append(None)
    known_targets.extend(source_targets)

    target_keys = {target.as_pointer() if target is not None else None for target in known_targets}
    if len(target_keys) > 1:
        return False, "Controllers must be linked to the same mesh (or all be unlinked)"

    final_target = destination_target
    if final_target is None and not destination_has_splines:
        final_target = next((target for target in source_targets if target is not None), None)
        # An empty group can inherit the common target from its first source.

    destination_bindings = _load_spline_bindings(group)
    if len(destination_bindings) != len(group.data.splines):
        return False, "Destination group has an invalid spline-binding table"

    source_info = []
    total_to_copy = 0
    for source in sources:
        bindings = _load_spline_bindings(source)
        if len(bindings) != len(source.data.splines):
            return False, f"'{source.name}' has an invalid spline-binding table"
        source_info.append((source, bindings, _ensure_object_uuid(source)))
        total_to_copy += len(source.data.splines)

    if total_to_copy == 0:
        return False, "Selected controllers do not contain any splines"

    destination_uuid = _ensure_object_uuid(group)
    source_offsets = {}
    next_spline_index = len(group.data.splines)
    for source, _source_bindings, source_uuid in source_info:
        source_offsets[source_uuid] = next_spline_index
        next_spline_index += len(source.data.splines)

    old_groups = _read_weld_groups()
    rewritten_groups = []
    affected_uuids = {destination_uuid}
    for weld_group in old_groups:
        updated_members = []
        for member in weld_group.get("members", []):
            member_copy = dict(member)
            source_match = next(
                (info for info in source_info if member_copy.get("object_uuid") == info[2]),
                None,
            )
            if source_match is not None:
                _source_obj, _source_bindings, source_uuid = source_match
                member_copy["object_uuid"] = destination_uuid
                member_copy["spline_index"] = int(member_copy.get("spline_index", 0)) + source_offsets[source_uuid]
                affected_uuids.add(source_uuid)
            if member_copy.get("object_uuid"):
                affected_uuids.add(member_copy["object_uuid"])
            updated_members.append(member_copy)
        rewritten_groups.append({"id": weld_group["id"], "members": updated_members})

    # Record append-target state before the source objects are removed.
    should_append = bool(group.get("mio3p_append_target", False)) or any(
        bool(source.get("mio3p_append_target", False)) for source in sources
    )

    original_spline_count = len(group.data.splines)
    original_bindings = list(destination_bindings)
    try:
        for source, source_bindings, _source_uuid in source_info:
            for source_spline in source.data.splines:
                _copy_spline_to_controller(source, source_spline, group)
            # Bindings follow the exact spline order appended above.
            destination_bindings.extend(source_bindings)

        _store_spline_bindings(group, destination_bindings)
        group.data.update_tag()
    except Exception as exc:
        # Best-effort rollback: remove splines appended during this operation.
        try:
            while len(group.data.splines) > original_spline_count:
                group.data.splines.remove(group.data.splines[-1])
            _store_spline_bindings(group, original_bindings)
        except Exception:
            pass
        debug_log(f"CONTROLLER GROUP MERGE ERROR: target={group.name!r}", exc)
        return False, f"Could not copy controller splines: {exc}"

    # If this was a new empty unlinked group, inherit the common mesh target now.
    if final_target is not None:
        group[TARGET_TAG] = final_target.name
        group[TARGET_UUID_KEY] = _ensure_object_uuid(final_target)

    # Persist updated weld references only after all geometry and bindings copied.
    _write_weld_groups(rewritten_groups, affected_uuids)

    # Remove the old controller objects; their curves now live as splines in group.
    removed_names = []
    for source, _bindings, source_uuid in source_info:
        removed_names.append(source.name)
        bpy.data.objects.remove(source, do_unlink=True)

    # Keep one unique append target for this mesh, and carry over any checked source.
    if final_target is not None:
        for other in controllers_for_target(final_target):
            if other != group:
                other["mio3p_append_target"] = False
    group["mio3p_append_target"] = should_append

    if final_target is not None and group.get("mio3p_live", True):
        sync_controller(group, force=True)

    debug_log(
        f"GROUP MERGE: destination={group.name!r}, moved={len(sources)}, "
        f"splines_added={total_to_copy}, removed={removed_names}"
    )
    return True, f"Moved {total_to_copy} spline(s) from {len(sources)} controller(s) into '{group.name}'"


# ---------------------------------------------------------------------------
# Operators
# ---------------------------------------------------------------------------


class OBJECT_OT_mio3p_create_group(Operator):
    bl_idname = "object.mio3p_create_group"
    bl_label = "Create Group"
    bl_description = "Create an empty controller object that can contain multiple splines"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and (obj.type == 'MESH' or _is_controller(obj)))

    def execute(self, context):
        active = context.active_object
        if active is not None and active.mode != 'OBJECT':
            try:
                bpy.ops.object.mode_set(mode='OBJECT')
            except RuntimeError:
                pass

        target = active if active is not None and active.type == 'MESH' else _peek_target(active)
        template = active if _is_controller(active) else None
        try:
            group = _create_controller_group(context, target=target, template_controller=template)
        except Exception as exc:
            debug_log("CREATE GROUP ERROR", exc)
            self.report({'ERROR'}, f"Could not create group: {exc}")
            return {'CANCELLED'}

        # Preserve the existing selection, so selected controllers can be moved
        # into the new group immediately with its arrow button.
        group.select_set(True)
        context.view_layer.objects.active = group
        self.report({'INFO'}, f"Created group '{group.name}'")
        return {'FINISHED'}


class OBJECT_OT_mio3p_move_selected_to_group(Operator):
    bl_idname = "object.mio3p_move_selected_to_group"
    bl_label = "Move Selected Controllers into Group"
    bl_description = "Move selected controller objects into this group as additional splines"
    bl_options = {'REGISTER', 'UNDO'}

    group_name: StringProperty(options={'HIDDEN'})

    @classmethod
    def poll(cls, context):
        return bool(context.selected_objects)

    def execute(self, context):
        group = bpy.data.objects.get(self.group_name)
        if not _is_controller(group):
            self.report({'ERROR'}, "Destination group no longer exists")
            return {'CANCELLED'}

        selected = list(context.selected_objects)
        if context.active_object is not None and context.active_object.mode != 'OBJECT':
            try:
                bpy.ops.object.mode_set(mode='OBJECT')
            except RuntimeError:
                self.report({'ERROR'}, "Could not leave Edit Mode")
                return {'CANCELLED'}

        success, message = merge_selected_controllers_into_group(group, selected)
        if not success:
            self.report({'WARNING'}, message)
            return {'CANCELLED'}

        bpy.ops.object.select_all(action='DESELECT')
        group.select_set(True)
        context.view_layer.objects.active = group
        self.report({'INFO'}, message)
        if context.area:
            context.area.tag_redraw()
        return {'FINISHED'}


class OBJECT_OT_mio3p_create_from_selection(Operator):
    bl_idname = "object.mio3p_create_from_selection"
    bl_label = "Create Persistent Curves"
    bl_description = "Create controller objects or append splines to the checked controller"
    bl_options = {'REGISTER', 'UNDO'}

    control_points: IntProperty(name="Control Points", default=4, min=2, max=30)
    segments: IntProperty(name="Segments (resolution)", default=10, min=2, max=64)
    clamp: FloatProperty(name="Roundness", default=1.2, min=0.1, max=3.0)

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj and obj.type == 'MESH' and obj.mode == 'EDIT'

    def execute(self, context):
        target = context.active_object
        append_target = append_target_for_mesh(target)
        created = create_controllers_from_selection(
            context,
            control_num=self.control_points,
            segments=self.segments,
            clamp=self.clamp,
        )
        if not created:
            self.report({'WARNING'}, "No open edge loops found (closed loops are not supported yet)")
            return {'CANCELLED'}
        if append_target is not None:
            self.report({'INFO'}, f"Added spline(s) to {append_target.name}")
        else:
            self.report({'INFO'}, f"Created {len(created)} controller object(s)")
        return {'FINISHED'}


class OBJECT_OT_mio3p_select_controller(Operator):
    bl_idname = "object.mio3p_select_controller"
    bl_label = "Edit Controller"
    bl_description = "Select this controller object and enter Edit Mode"
    bl_options = {'REGISTER', 'UNDO'}

    controller_name: StringProperty(name="Controller")

    @classmethod
    def poll(cls, context):
        return context.active_object is not None

    def execute(self, context):
        controller = bpy.data.objects.get(self.controller_name)
        if not _is_controller(controller):
            self.report({'ERROR'}, "Controller object not found")
            return {'CANCELLED'}

        if context.object and context.object.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')
        bpy.ops.object.select_all(action='DESELECT')
        controller.select_set(True)
        context.view_layer.objects.active = controller
        bpy.ops.object.mode_set(mode='EDIT')
        return {'FINISHED'}


class OBJECT_OT_mio3p_sync(Operator):
    bl_idname = "object.mio3p_sync"
    bl_label = "Sync Mesh Now"
    bl_description = "Force update of the linked mesh from this curve"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return _is_controller(context.active_object)

    def execute(self, context):
        ok = sync_controller(context.active_object, force=True)
        if ok:
            self.report({'INFO'}, "Mesh updated")
        else:
            self.report({'WARNING'}, "Sync failed (check target mesh / binding)")
        return {'FINISHED'}


class OBJECT_OT_mio3p_edit_mesh(Operator):
    bl_idname = "object.mio3p_edit_mesh"
    bl_label = "Edit Target Mesh"
    bl_description = "Switch to the linked mesh object"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return _is_controller(context.active_object)

    def execute(self, context):
        ctrl = context.active_object
        target = _resolve_target(ctrl)
        if target is None:
            self.report({'ERROR'}, "Target mesh not found")
            return {'CANCELLED'}
        bpy.ops.object.mode_set(mode='OBJECT')
        bpy.ops.object.select_all(action='DESELECT')
        target.select_set(True)
        context.view_layer.objects.active = target
        bpy.ops.object.mode_set(mode='EDIT')
        return {'FINISHED'}


class OBJECT_OT_mio3p_remove_controller(Operator):
    bl_idname = "object.mio3p_remove_controller"
    bl_label = "Delete Controller"
    bl_description = "Delete this curve controller (mesh keeps current shape)"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return _is_controller(context.active_object)

    def execute(self, context):
        ctrl = context.active_object
        name = ctrl.name
        object_uuid = ctrl.get(OBJECT_UUID_KEY)
        if object_uuid:
            groups = _read_weld_groups()
            affected = [group for group in groups if any(
                member.get("object_uuid") == object_uuid for member in group.get("members", [])
            )]
            remaining = [group for group in groups if group not in affected]
            participant_uuids = {
                member.get("object_uuid")
                for group in affected
                for member in group.get("members", [])
                if member.get("object_uuid")
            }
            _write_weld_groups(remaining, participant_uuids)
        bpy.data.objects.remove(ctrl, do_unlink=True)
        self.report({'INFO'}, f"Removed {name}")
        return {'FINISHED'}


class OBJECT_OT_mio3p_detach(Operator):
    bl_idname = "object.mio3p_detach"
    bl_label = "Detach Link"
    bl_description = "Remove the link but keep both the Curve and the Mesh"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        if obj is None:
            return False
        if _is_controller(obj):
            return True
        return obj.type == 'MESH' and bool(controllers_for_target(obj))

    def execute(self, context):
        obj = context.active_object
        if _is_controller(obj):
            obj[CONTROLLER_TAG] = False
            if TARGET_TAG in obj:
                del obj[TARGET_TAG]
            self.report({'INFO'}, "Link detached")
        else:
            for c in controllers_for_target(obj):
                c[CONTROLLER_TAG] = False
                if TARGET_TAG in c:
                    del c[TARGET_TAG]
            self.report({'INFO'}, "All links to this mesh detached")
        return {'FINISHED'}


class OBJECT_OT_mio3p_select_controllers(Operator):
    bl_idname = "object.mio3p_select_controllers"
    bl_label = "Select Controllers"
    bl_description = "Select all curve controllers linked to this mesh"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj and obj.type == 'MESH' and bool(controllers_for_target(obj))

    def execute(self, context):
        target = context.active_object
        bpy.ops.object.mode_set(mode='OBJECT')
        bpy.ops.object.select_all(action='DESELECT')
        ctrls = controllers_for_target(target)
        for c in ctrls:
            c.select_set(True)
        if ctrls:
            context.view_layer.objects.active = ctrls[0]
            bpy.ops.object.mode_set(mode='EDIT')
        return {'FINISHED'}


class OBJECT_OT_mio3p_weld_points(Operator):
    bl_idname = "object.mio3p_weld_points"
    bl_label = "Weld Selected Points"
    bl_description = "Weld selected Bezier control points, including points within the same controller object"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return can_weld_selected_points(context)

    def execute(self, context):
        success, message = weld_selected_controller_points(context)
        if success:
            self.report({'INFO'}, message)
            return {'FINISHED'}
        self.report({'WARNING'}, message)
        return {'CANCELLED'}


class OBJECT_OT_mio3p_unweld_point(Operator):
    bl_idname = "object.mio3p_unweld_point"
    bl_label = "Unweld Point"
    bl_description = "Detach this Bezier point from its weld group; other group members stay welded"
    bl_options = {'REGISTER', 'UNDO'}

    object_uuid: StringProperty(options={'HIDDEN'})
    spline_index: IntProperty(options={'HIDDEN'})
    point_index: IntProperty(options={'HIDDEN'})
    group_id: StringProperty(options={'HIDDEN'})

    def execute(self, context):
        success, message = unweld_controller_point(
            self.object_uuid,
            self.spline_index,
            self.point_index,
            self.group_id,
        )
        if success:
            self.report({'INFO'}, message)
            if context.area:
                context.area.tag_redraw()
            return {'FINISHED'}
        self.report({'WARNING'}, message)
        return {'CANCELLED'}


# ---------------------------------------------------------------------------
# Live update handler
# ---------------------------------------------------------------------------

@persistent
def _depsgraph_handler(scene, depsgraph):
    global _updating
    if _updating:
        return

    # Curve Edit Mode can report the updated Curve datablock rather than
    # its Object. Handle both forms so editing splines keeps working.
    try:
        changed_controllers = []
        for update in depsgraph.updates:
            id_data = update.id
            if not (update.is_updated_geometry or update.is_updated_transform):
                continue

            if isinstance(id_data, bpy.types.Object):
                if _is_controller(id_data) and id_data not in changed_controllers:
                    changed_controllers.append(id_data)
            elif isinstance(id_data, bpy.types.Curve):
                for obj in bpy.data.objects:
                    if (
                        _is_controller(obj)
                        and obj.data == id_data
                        and obj not in changed_controllers
                    ):
                        changed_controllers.append(obj)

        processed = set()
        for controller in changed_controllers:
            if controller.as_pointer() in processed:
                continue
            debug_log(f"DEPSGRAPH: changed controller={controller.name!r}")
            welded = _propagate_welds_from_controller(controller)
            if welded:
                for affected in welded:
                    processed.add(affected.as_pointer())
                    sync_controller(affected)
            else:
                processed.add(controller.as_pointer())
                sync_controller(controller)
    except Exception as exc:
        debug_log("DEPSGRAPH HANDLER ERROR", exc)
        print(f"[Mio3 Persistent] depsgraph handler error: {exc}")


@persistent
def _restore_links_after_load(_dummy):
    """Rebuild legacy links and refresh live meshes after opening a .blend."""
    global _updating
    _updating = False
    restored = 0
    unresolved = 0

    for controller in list(bpy.data.objects):
        if not _is_controller(controller):
            continue
        target = _resolve_target(controller)
        if target is None:
            unresolved += 1
            print(
                f"[Mio3 Persistent] Cannot restore '{controller.name}': "
                f"target mesh '{controller.get(TARGET_TAG, '')}' was not found."
            )
            continue

        # Validate that serialized per-spline bindings survived the file load.
        bindings = _load_spline_bindings(controller)
        if len(bindings) != len(controller.data.splines):
            print(
                f"[Mio3 Persistent] Binding count mismatch on '{controller.name}': "
                f"{len(bindings)} bindings for {len(controller.data.splines)} splines."
            )
            _mark_structural_break(
                controller,
                f"load-time spline/binding mismatch "
                f"(splines={len(controller.data.splines)}, bindings={len(bindings)})",
            )
            continue

        # Seed topology fingerprint for older controllers that predate the guard.
        if controller.get("mio3p_target_vert_count") is None:
            _store_target_vert_count(controller, target)

        # Do not force-sync disabled links. A live link is evaluated once after
        # load, so the mesh immediately reflects the saved controller shape.
        if controller.get("mio3p_live", True):
            if sync_controller(controller, force=True):
                restored += 1

    print(
        f"[Mio3 Persistent] File loaded: restored {restored} live controller(s), "
        f"unresolved targets: {unresolved}."
    )
    debug_log(f"LOAD: restored={restored}, unresolved={unresolved}, controllers={sum(1 for o in bpy.data.objects if _is_controller(o))}")


def _recover_stale_native_handle_visibility():
    """Recover a stale NONE setting left by an older add-on build after reload."""
    try:
        controller_is_editing = any(
            _is_controller(obj) and getattr(obj, "mode", None) == 'EDIT'
            for obj in bpy.data.objects
        )
        if controller_is_editing:
            return
        recovered = 0
        for window in bpy.context.window_manager.windows:
            screen = getattr(window, "screen", None)
            if screen is None:
                continue
            for area in screen.areas:
                if area.type != 'VIEW_3D':
                    continue
                for space in area.spaces:
                    if getattr(space, "type", None) == 'VIEW_3D' and space.overlay.display_handle == 'NONE':
                        # Older versions could leave this viewport-wide switch at NONE
                        # after their Python state was reloaded. SELECTED is Blender's
                        # standard default and restores normal curve editing.
                        space.overlay.display_handle = 'SELECTED'
                        recovered += 1
                        area.tag_redraw()
        if recovered:
            debug_log(f"RECOVERED STALE HANDLE DISPLAY SETTINGS: {recovered}")
    except Exception as exc:
        debug_log("STALE HANDLE DISPLAY RECOVERY ERROR", exc)


def register_handlers():
    global _handlers_registered
    debug_log("REGISTER HANDLERS")
    _recover_stale_native_handle_visibility()
    # Check the actual Blender handler lists instead of relying only on this
    # module flag: Blender can reload scripts while preserving Python state.
    if _depsgraph_handler not in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.append(_depsgraph_handler)
    if _restore_links_after_load not in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.append(_restore_links_after_load)
    register_viewport_draw_handler()
    _handlers_registered = True


def unregister_handlers():
    global _handlers_registered
    debug_log("UNREGISTER HANDLERS")
    for handlers, callback in (
        (bpy.app.handlers.depsgraph_update_post, _depsgraph_handler),
        (bpy.app.handlers.load_post, _restore_links_after_load),
    ):
        if callback in handlers:
            try:
                handlers.remove(callback)
            except ValueError:
                pass
    unregister_viewport_draw_handler()
    _restore_all_native_handle_visibility()
    _handlers_registered = False


# ---------------------------------------------------------------------------
# Controller-only viewport color overlay
# ---------------------------------------------------------------------------


def _get_overlay_color(preference_name, fallback):
    """Read an RGBA preference without allowing UI drawing to break the viewport."""
    try:
        addon = bpy.context.preferences.addons.get(__package__)
        preferences = addon.preferences if addon else None
        value = getattr(preferences, preference_name, fallback) if preferences else fallback
        if len(value) == 3:
            return (float(value[0]), float(value[1]), float(value[2]), 1.0)
        return tuple(float(component) for component in value[:4])
    except Exception:
        return fallback


def _append_bezier_segment(output, matrix, p0, p1, steps=24):
    """Append sampled world-space points along one cubic Bezier segment."""
    for step in range(steps + 1):
        t = step / steps
        one_minus = 1.0 - t
        local = (
            p0.co * (one_minus ** 3)
            + p0.handle_right * (3.0 * one_minus * one_minus * t)
            + p1.handle_left * (3.0 * one_minus * t * t)
            + p1.co * (t ** 3)
        )
        output.append(matrix @ local)


def _welded_point_keys_for_controller(controller):
    """Return set of (spline_index, point_index) that belong to any weld group."""
    object_uuid = controller.get(OBJECT_UUID_KEY)
    if not object_uuid:
        return set()
    keys = set()
    for group in _read_weld_groups():
        for member in group.get("members", []):
            if str(member.get("object_uuid", "")) != str(object_uuid):
                continue
            try:
                keys.add((int(member.get("spline_index", -1)), int(member.get("point_index", -1))))
            except (TypeError, ValueError):
                continue
    return keys


def _curve_overlay_geometry(controller):
    """Return spline lines and anchors split by selection and weld status."""
    matrix = controller.matrix_world
    curve_lines = []
    unselected_anchors = []
    selected_anchors = []
    weld_unselected_anchors = []
    weld_selected_anchors = []
    welded_keys = _welded_point_keys_for_controller(controller)

    for spline_index, spline in enumerate(controller.data.splines):
        if spline.type == 'BEZIER':
            points = spline.bezier_points
            count = len(points)
            if count == 0:
                continue
            segment_count = count if spline.use_cyclic_u else count - 1
            for index in range(max(0, segment_count)):
                next_index = (index + 1) % count
                sampled = []
                _append_bezier_segment(
                    sampled, matrix, points[index], points[next_index], steps=20
                )
                for sample_index in range(len(sampled) - 1):
                    curve_lines.extend((sampled[sample_index], sampled[sample_index + 1]))

            for point_index, point in enumerate(points):
                is_selected = bool(
                    point.select_control_point
                    or point.select_left_handle
                    or point.select_right_handle
                )
                is_welded = (spline_index, point_index) in welded_keys
                if is_welded:
                    destination = weld_selected_anchors if is_selected else weld_unselected_anchors
                else:
                    destination = selected_anchors if is_selected else unselected_anchors
                destination.append(matrix @ point.co)
        else:
            raw_points = getattr(spline, 'points', ())
            coords = []
            for point in raw_points:
                co = point.co
                local = Vector((co[0], co[1], co[2]))
                coords.append(matrix @ local)
            if len(coords) >= 2:
                for index in range(len(coords) - 1):
                    curve_lines.extend((coords[index], coords[index + 1]))
                if spline.use_cyclic_u and len(coords) > 2:
                    curve_lines.extend((coords[-1], coords[0]))
            for point, co in zip(raw_points, coords):
                destination = selected_anchors if bool(getattr(point, "select", False)) else unselected_anchors
                destination.append(co)

    return (
        curve_lines,
        unselected_anchors,
        selected_anchors,
        weld_unselected_anchors,
        weld_selected_anchors,
    )


def _draw_overlay_batch(shader, primitive, vertices, color):
    if not vertices:
        return
    from gpu_extras.batch import batch_for_shader
    batch = batch_for_shader(shader, primitive, {"pos": vertices})
    shader.bind()
    shader.uniform_float("color", color)
    batch.draw(shader)


def _append_circle_triangles(output, center, right, up, radius, segments=16):
    """Append a filled camera-facing circle using world-space marker radius."""
    ring = []
    for index in range(segments):
        angle = (2.0 * math.pi * index) / segments
        ring.append(center + right * (math.cos(angle) * radius) + up * (math.sin(angle) * radius))
    for index in range(segments):
        output.extend((center, ring[index], ring[(index + 1) % segments]))


def _append_square_triangles(output, center, right, up, radius):
    """Append a filled camera-facing square in world units."""
    corners = (
        center - right * radius - up * radius,
        center + right * radius - up * radius,
        center + right * radius + up * radius,
        center - right * radius + up * radius,
    )
    output.extend((corners[0], corners[1], corners[2], corners[0], corners[2], corners[3]))


def _marker_batches(points, right, up, radius, shape):
    """Build fill and optional outline geometry for one point-color group."""
    fill = []
    outline = []
    for center in points:
        if shape == 'SQUARE':
            _append_square_triangles(fill, center, right, up, radius)
        elif shape == 'CIRCLE':
            _append_circle_triangles(fill, center, right, up, radius)
        else:  # Blender-like marker: dark rim plus a smaller colored circular core.
            _append_circle_triangles(outline, center, right, up, radius, segments=16)
            _append_circle_triangles(fill, center, right, up, radius * 0.68, segments=16)
    return fill, outline


def _get_controller_edit_state(context):
    """Return edited add-on controllers and whether the viewport can hide handles safely.

    View3DOverlay.display_handle is a viewport-wide setting, not per-object.
    Therefore hide handles only when every Curve object in this multi-object
    Edit Mode session belongs to this add-on. If an ordinary Curve is also in
    Edit Mode, preserve native handles for all objects rather than hiding them
    from the user's unrelated curve.

    Also gated by Preferences > Hide Curve Handles.
    """
    active = getattr(context, "active_object", None)
    if not _is_controller(active) or getattr(active, "mode", None) != 'EDIT':
        return [], False
    if not _preference_bool("hide_curve_handles", True):
        return [], False
    objects = getattr(context, "objects_in_mode", None) or (active,)
    edit_curves = [
        obj for obj in objects
        if getattr(obj, "type", None) == 'CURVE' and getattr(obj, "mode", None) == 'EDIT'
    ]
    controllers = [obj for obj in edit_curves if _is_controller(obj)]
    can_hide_native_handles = bool(controllers) and all(_is_controller(obj) for obj in edit_curves)
    return controllers, can_hide_native_handles


def _update_native_handle_visibility(context, hide_handles):
    """Hide native Bezier handles visually while editing an add-on controller."""
    try:
        if not _preference_bool("hide_curve_handles", True):
            hide_handles = False
        area = getattr(context, "area", None)
        if area is None or area.type != 'VIEW_3D':
            return
        space = area.spaces.active
        overlay = space.overlay
        key = space.as_pointer()
        if hide_handles:
            if key not in _viewport_handle_display_states:
                _viewport_handle_display_states[key] = str(overlay.display_handle)
            if overlay.display_handle != 'NONE':
                overlay.display_handle = 'NONE'
                area.tag_redraw()
        else:
            original = _viewport_handle_display_states.pop(key, None)
            if original is not None and overlay.display_handle == 'NONE':
                overlay.display_handle = original
                area.tag_redraw()
    except Exception as exc:
        debug_log("NATIVE HANDLE VISIBILITY ERROR", exc)


def _restore_all_native_handle_visibility():
    """Restore per-viewport handle display settings when add-on is disabled."""
    if not _viewport_handle_display_states:
        return
    remaining = dict(_viewport_handle_display_states)
    try:
        wm = bpy.context.window_manager
        for window in wm.windows:
            screen = getattr(window, "screen", None)
            if screen is None:
                continue
            for area in screen.areas:
                if area.type != 'VIEW_3D':
                    continue
                for space in area.spaces:
                    if getattr(space, "type", None) != 'VIEW_3D':
                        continue
                    key = space.as_pointer()
                    original = remaining.pop(key, None)
                    if original is not None:
                        space.overlay.display_handle = original
    except Exception as exc:
        debug_log("RESTORE NATIVE HANDLE VISIBILITY ERROR", exc)
    _viewport_handle_display_states.clear()


def _draw_controller_color_overlay():
    """Draw controller identity colors only while the user is editing controller objects."""
    global _viewport_overlay_error_signature, _viewport_overlay_draw_logged
    try:
        context = bpy.context
        area = getattr(context, "area", None)
        if area is None or area.type != 'VIEW_3D':
            return

        controllers, can_hide_native_handles = _get_controller_edit_state(context)
        _update_native_handle_visibility(context, can_hide_native_handles)
        if not controllers:
            return

        import gpu
        from gpu_extras.batch import batch_for_shader
        line_shader = gpu.shader.from_builtin('UNIFORM_COLOR')
        fill_shader = gpu.shader.from_builtin('UNIFORM_COLOR')

        curve_color = _get_overlay_color(
            "controller_line_color", (0.035, 0.72, 0.66, 1.0)
        )
        unselected_color = _get_overlay_color(
            "anchor_point_color", (0.26, 0.96, 0.86, 1.0)
        )
        selected_color = _get_overlay_color(
            "anchor_selected_color", (1.0, 0.58, 0.12, 1.0)
        )
        weld_unselected_color = _get_overlay_color(
            "weld_point_color", (0.92, 0.35, 0.95, 1.0)
        )
        weld_selected_color = _get_overlay_color(
            "weld_selected_color", (1.0, 0.22, 0.55, 1.0)
        )
        try:
            addon = bpy.context.preferences.addons.get(__package__)
            prefs = addon.preferences if addon else None
            line_thickness = float(getattr(prefs, "controller_line_thickness", 2.0)) if prefs else 2.0
            point_size = float(getattr(prefs, "controller_point_size", 0.06)) if prefs else 0.06
            point_shape = str(getattr(prefs, "controller_point_shape", 'BLENDER')) if prefs else 'BLENDER'
        except Exception:
            line_thickness, point_size, point_shape = 2.0, 0.06, 'BLENDER'

        all_curve_lines = []
        all_unselected_anchors = []
        all_selected_anchors = []
        all_weld_unselected = []
        all_weld_selected = []
        for controller in controllers:
            curve, unselected, selected, weld_unselected, weld_selected = _curve_overlay_geometry(controller)
            all_curve_lines.extend(curve)
            all_unselected_anchors.extend(unselected)
            all_selected_anchors.extend(selected)
            all_weld_unselected.extend(weld_unselected)
            all_weld_selected.extend(weld_selected)

        # Billboards use a fixed size in world units, not fixed pixels. They
        # therefore shrink naturally as the user zooms out, avoiding a viewport
        # full of oversized markers at distant views.
        region_3d = getattr(area.spaces.active, "region_3d", None)
        rotation = getattr(region_3d, "view_rotation", None)
        if rotation is not None:
            right = rotation @ Vector((1.0, 0.0, 0.0))
            up = rotation @ Vector((0.0, 1.0, 0.0))
        else:
            right, up = Vector((1.0, 0.0, 0.0)), Vector((0.0, 1.0, 0.0))
        radius = max(0.0005, point_size * 0.5)
        unselected_fill, unselected_outline = _marker_batches(
            all_unselected_anchors, right, up, radius, point_shape
        )
        selected_fill, selected_outline = _marker_batches(
            all_selected_anchors, right, up, radius, point_shape
        )
        weld_unselected_fill, weld_unselected_outline = _marker_batches(
            all_weld_unselected, right, up, radius, point_shape
        )
        weld_selected_fill, weld_selected_outline = _marker_batches(
            all_weld_selected, right, up, radius, point_shape
        )

        try:
            gpu.state.blend_set('ALPHA')
            gpu.state.depth_test_set('NONE')
            gpu.state.depth_mask_set(False)
            gpu.state.line_width_set(max(0.5, min(8.0, line_thickness)))
            _draw_overlay_batch(line_shader, 'LINES', all_curve_lines, curve_color)

            rim_color = (0.015, 0.045, 0.05, 0.95)
            _draw_overlay_batch(fill_shader, 'TRIS', unselected_outline, rim_color)
            _draw_overlay_batch(fill_shader, 'TRIS', selected_outline, rim_color)
            _draw_overlay_batch(fill_shader, 'TRIS', weld_unselected_outline, rim_color)
            _draw_overlay_batch(fill_shader, 'TRIS', weld_selected_outline, rim_color)
            _draw_overlay_batch(fill_shader, 'TRIS', unselected_fill, unselected_color)
            _draw_overlay_batch(fill_shader, 'TRIS', selected_fill, selected_color)
            _draw_overlay_batch(fill_shader, 'TRIS', weld_unselected_fill, weld_unselected_color)
            _draw_overlay_batch(fill_shader, 'TRIS', weld_selected_fill, weld_selected_color)
        finally:
            # Never leak GPU state into Blender's subsequent viewport drawing,
            # even if a batch fails while building or drawing.
            gpu.state.depth_mask_set(True)
            gpu.state.line_width_set(1.0)
            gpu.state.depth_test_set('NONE')
            gpu.state.blend_set('NONE')

        _viewport_overlay_error_signature = None
        if not _viewport_overlay_draw_logged:
            debug_log(
                "VIEWPORT COLOR OVERLAY DRAW OK (EDIT MODE ONLY; SELECTED/UNSELECTED/WELD COLORS; "
                "WORLD-SCALE MARKERS; PER-CONTROLLER-ONLY HANDLE HIDE)"
            )
            _viewport_overlay_draw_logged = True
    except Exception as exc:
        signature = (type(exc).__name__, str(exc))
        if signature != _viewport_overlay_error_signature:
            debug_log("VIEWPORT COLOR OVERLAY ERROR", exc)
            _viewport_overlay_error_signature = signature


def register_viewport_draw_handler():
    global _viewport_draw_handle
    if _viewport_draw_handle is not None:
        return
    try:
        _viewport_draw_handle = bpy.types.SpaceView3D.draw_handler_add(
            _draw_controller_color_overlay, (), 'WINDOW', 'POST_VIEW'
        )
        debug_log("VIEWPORT COLOR OVERLAY REGISTERED")
    except Exception as exc:
        _viewport_draw_handle = None
        debug_log("VIEWPORT COLOR OVERLAY REGISTER ERROR", exc)


def unregister_viewport_draw_handler():
    global _viewport_draw_handle
    if _viewport_draw_handle is None:
        return
    try:
        bpy.types.SpaceView3D.draw_handler_remove(_viewport_draw_handle, 'WINDOW')
    except Exception as exc:
        debug_log("VIEWPORT COLOR OVERLAY UNREGISTER ERROR", exc)
    _viewport_draw_handle = None


_addon_keymaps = []


def register_keymaps():
    """Register Alt+LMB endpoint picking and the Alt+S roundness tool.

    Ordinary LMB / Shift+LMB are intentionally left entirely to Blender so
    native curve-point selection behaves normally.
    """
    unregister_keymaps()
    wm = bpy.context.window_manager
    keyconfig = getattr(wm, "keyconfigs", None)
    addon_keyconfig = getattr(keyconfig, "addon", None) if keyconfig else None
    if addon_keyconfig is None:
        return

    keymap = addon_keyconfig.keymaps.new(name="3D View", space_type='VIEW_3D')
    # Alt+LMB remains an explicit nearest-endpoint gesture.
    for with_shift in (False, True):
        item = keymap.keymap_items.new(
            OBJECT_OT_mio3p_pick_endpoint.bl_idname,
            type='LEFTMOUSE',
            value='PRESS',
            alt=True,
            shift=with_shift,
            head=True,
        )
        _addon_keymaps.append((keymap, item))

    # In Curve Edit Mode, Alt+S normally changes point radius. For our tagged
    # controller objects it adjusts the shared Mio3 Flex Roundness instead.
    curve_keymap = addon_keyconfig.keymaps.new(
        name="Curve",
        space_type='EMPTY',
        region_type='WINDOW',
    )
    item = curve_keymap.keymap_items.new(
        OBJECT_OT_mio3p_adjust_roundness.bl_idname,
        type='S',
        value='PRESS',
        alt=True,
    )
    _addon_keymaps.append((curve_keymap, item))

def unregister_keymaps():
    for keymap, item in reversed(_addon_keymaps):
        try:
            keymap.keymap_items.remove(item)
        except (ReferenceError, RuntimeError, ValueError):
            pass
    _addon_keymaps.clear()

    # A previous add-on reload may have left untracked addon-keyconfig entries.
    # Remove the obsolete normal-LMB interceptor explicitly so it cannot keep
    # eating clicks after upgrading to this version.
    try:
        keyconfigs = bpy.context.window_manager.keyconfigs
        addon_keyconfig = getattr(keyconfigs, "addon", None)
        if addon_keyconfig is not None:
            for keymap in addon_keyconfig.keymaps:
                for item in list(keymap.keymap_items):
                    if item.idname == "object.mio3p_anchor_priority":
                        keymap.keymap_items.remove(item)
    except Exception as exc:
        debug_log("REMOVE STALE ANCHOR PRIORITY KEYMAP ERROR", exc)


# ---------------------------------------------------------------------------
# Property accessors (for the panel)
# ---------------------------------------------------------------------------

def get_live(self):
    return bool(self.get("mio3p_live", True))


def set_live(self, value):
    self["mio3p_live"] = bool(value)


def get_segments(self):
    return int(self.get("mio3p_segments", 10))


def set_segments(self, value):
    self["mio3p_segments"] = max(2, min(64, int(value)))
    # Immediate feedback
    if _is_controller(self):
        sync_controller(self, force=True)


def get_clamp(self):
    return float(self.get("mio3p_clamp", 1.2))


def set_clamp(self, value):
    self["mio3p_clamp"] = float(value)
    if _is_controller(self):
        sync_controller(self, force=True)


def get_append_target(self):
    return bool(self.get("mio3p_append_target", False))


def set_append_target(self, value):
    value = bool(value)
    if value:
        target = _resolve_target(self)
        if target is not None:
            for other in controllers_for_target(target):
                if other != self:
                    other["mio3p_append_target"] = False
    self["mio3p_append_target"] = value


# ---------------------------------------------------------------------------
# Mio3 Flex Roundness modal operator
# ---------------------------------------------------------------------------

class OBJECT_OT_mio3p_adjust_roundness(Operator):
    """Adjust the controller's Mio3 Flex roundness interactively"""
    bl_idname = "object.mio3p_adjust_roundness"
    bl_label = "Adjust Mio3 Flex Roundness"
    bl_description = "Drag vertically to change the controller's Mio3 Flex Roundness"
    bl_options = {'REGISTER', 'UNDO', 'BLOCKING'}

    roundness: FloatProperty(
        name="Roundness",
        description="Mio3 Flex tangent clamp factor for this controller",
        default=1.2,
        min=0.1,
        max=3.0,
        precision=3,
    )

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        # This wrapper is installed in Blender's Curve keymap. It also needs
        # to pass Alt+S through explicitly for ordinary Curve objects.
        return bool(obj and obj.type == 'CURVE' and obj.mode == 'EDIT')

    def _apply_value(self, context, value):
        value = max(0.1, min(3.0, float(value)))
        self.roundness = value
        controller = context.active_object
        if _is_controller(controller):
            controller.mio3p_clamp = value
        if context.area:
            context.area.header_text_set(
                f"Mio3 Flex Roundness: {value:.3f}  |  "
                "Move mouse: adjust  |  Wheel: fine adjust  |  LMB/Enter: confirm  |  RMB/Esc: cancel"
            )

    def _finish(self, context):
        if context.area:
            context.area.header_text_set(None)
        controller = context.active_object
        if _is_controller(controller):
            debug_log(
                f"ROUNDNESS CONFIRMED: controller={controller.name!r}, "
                f"roundness={self.roundness:.4f}"
            )
        return {'FINISHED'}

    def _cancel(self, context):
        controller = context.active_object
        if _is_controller(controller):
            controller.mio3p_clamp = self.initial_roundness
            debug_log(
                f"ROUNDNESS CANCELLED: controller={controller.name!r}, "
                f"restored={self.initial_roundness:.4f}"
            )
        if context.area:
            context.area.header_text_set(None)
        return {'CANCELLED'}

    def invoke(self, context, event):
        controller = context.active_object
        if not _is_controller(controller):
            # Keep the original Blender behavior for non-controller curves.
            return bpy.ops.transform.transform(
                'INVOKE_DEFAULT', mode='CURVE_SHRINKFATTEN'
            )

        self.initial_roundness = max(0.1, min(3.0, float(controller.get("mio3p_clamp", 1.2))))
        self.roundness = self.initial_roundness
        self.start_mouse_y = event.mouse_y
        self.wheel_offset = 0.0

        context.window_manager.modal_handler_add(self)
        self._apply_value(context, self.initial_roundness)
        return {'RUNNING_MODAL'}

    def modal(self, context, event):
        if not _is_controller(context.active_object):
            if context.area:
                context.area.header_text_set(None)
            return {'CANCELLED'}

        if event.type == 'MOUSEMOVE':
            # Moving upward increases roundness; 100 px changes it by 1.0.
            drag_delta = (event.mouse_y - self.start_mouse_y) * 0.01
            value = self.initial_roundness + drag_delta + self.wheel_offset
            if event.ctrl:
                value = round(value * 10.0) / 10.0
            self._apply_value(context, value)
            return {'RUNNING_MODAL'}

        if event.type in {'WHEELUPMOUSE', 'WHEELDOWNMOUSE'} and event.value == 'PRESS':
            step = 0.01 if event.shift else 0.05
            self.wheel_offset += step if event.type == 'WHEELUPMOUSE' else -step
            value = self.initial_roundness + (self.wheel_offset)
            # Keep the mouse-drag contribution while applying wheel adjustments.
            drag_delta = (getattr(event, 'mouse_y', self.start_mouse_y) - self.start_mouse_y) * 0.01
            value += drag_delta
            self._apply_value(context, value)
            return {'RUNNING_MODAL'}

        if event.type in {'LEFTMOUSE', 'RET', 'NUMPAD_ENTER', 'SPACE'} and event.value == 'PRESS':
            return self._finish(context)

        if event.type in {'RIGHTMOUSE', 'ESC'} and event.value == 'PRESS':
            return self._cancel(context)

        return {'RUNNING_MODAL'}

    def execute(self, context):
        controller = context.active_object
        if not _is_controller(controller):
            return {'CANCELLED'}
        controller.mio3p_clamp = self.roundness
        return {'FINISHED'}


# ---------------------------------------------------------------------------
# Explicit Alt+LMB endpoint picking
# ---------------------------------------------------------------------------


class OBJECT_OT_mio3p_pick_endpoint(Operator):
    """Select the nearest Bezier endpoint using the explicit Alt+LMB gesture."""
    bl_idname = "object.mio3p_pick_endpoint"
    bl_label = "Pick Mio3 Flex Endpoint"
    bl_description = "Alt+click to select the nearest Bezier endpoint anchor"

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return bool(obj and _is_controller(obj) and obj.type == 'CURVE' and obj.mode == 'EDIT')

    def invoke(self, context, event):
        controller = context.active_object
        region = context.region
        space = context.space_data
        if region is None or region.type != 'WINDOW' or space is None or not hasattr(space, 'region_3d'):
            return {'PASS_THROUGH'}

        mouse = Vector((event.mouse_region_x, event.mouse_region_y))
        best = None
        best_distance_sq = float('inf')

        try:
            from bpy_extras import view3d_utils
            rv3d = space.region_3d
            matrix = controller.matrix_world

            for spline_index, spline in enumerate(controller.data.splines):
                if spline.type != 'BEZIER' or spline.use_cyclic_u or len(spline.bezier_points) < 2:
                    continue

                for point_index in (0, len(spline.bezier_points) - 1):
                    point = spline.bezier_points[point_index]
                    screen = view3d_utils.location_3d_to_region_2d(
                        region, rv3d, matrix @ point.co
                    )
                    if screen is None:
                        continue
                    delta = Vector((screen.x, screen.y)) - mouse
                    distance_sq = delta.length_squared
                    if distance_sq < best_distance_sq:
                        best_distance_sq = distance_sq
                        best = (spline_index, point_index)
        except Exception as exc:
            debug_log("ENDPOINT PICK ERROR", exc)
            return {'PASS_THROUGH'}

        if best is None:
            return {'PASS_THROUGH'}

        extend = bool(event.shift)
        for spline in controller.data.splines:
            if spline.type == 'BEZIER':
                for point in spline.bezier_points:
                    if not extend:
                        point.select_control_point = False
                    point.select_left_handle = False
                    point.select_right_handle = False
            elif not extend:
                for point in spline.points:
                    point.select = False

        spline_index, point_index = best
        point = controller.data.splines[spline_index].bezier_points[point_index]
        point.select_control_point = True
        point.select_left_handle = False
        point.select_right_handle = False

        controller.data.update_tag()
        if context.area:
            context.area.tag_redraw()
        debug_log(
            f"ALT+LMB ENDPOINT PICK: controller={controller.name!r}, spline={spline_index}, "
            f"point={point_index}, distance_px={best_distance_sq ** 0.5:.2f}, extend={extend}"
        )
        return {'FINISHED'}


# ---------------------------------------------------------------------------
# Registration helpers
# ---------------------------------------------------------------------------

class OBJECT_OT_mio3p_save_debug_log(Operator):
    bl_idname = "object.mio3p_save_debug_log"
    bl_label = "Save Debug Log"
    bl_description = "Save the add-on diagnostic log so it can be shared for troubleshooting"

    filepath: StringProperty(subtype='FILE_PATH', default="mio3_flex_persistent_curves_debug.log")

    def invoke(self, context, event):
        self.filepath = os.path.join(os.path.expanduser("~"), "mio3_flex_persistent_curves_debug.log")
        context.window_manager.fileselect_add(self)
        return {'RUNNING_MODAL'}

    def execute(self, context):
        source = _debug_log_path()
        if not os.path.exists(source):
            self.report({'WARNING'}, "No log yet. Enable Debug Log and reproduce the issue first.")
            return {'CANCELLED'}
        try:
            import shutil
            shutil.copyfile(source, self.filepath)
        except Exception as exc:
            self.report({'ERROR'}, f"Could not save log: {exc}")
            return {'CANCELLED'}
        self.report({'INFO'}, f"Debug log saved: {self.filepath}")
        return {'FINISHED'}


_CLASSES = (
    OBJECT_OT_mio3p_create_group,
    OBJECT_OT_mio3p_move_selected_to_group,
    OBJECT_OT_mio3p_create_from_selection,
    OBJECT_OT_mio3p_select_controller,
    OBJECT_OT_mio3p_sync,
    OBJECT_OT_mio3p_edit_mesh,
    OBJECT_OT_mio3p_remove_controller,
    OBJECT_OT_mio3p_detach,
    OBJECT_OT_mio3p_select_controllers,
    OBJECT_OT_mio3p_weld_points,
    OBJECT_OT_mio3p_unweld_point,
    OBJECT_OT_mio3p_pick_endpoint,
    OBJECT_OT_mio3p_adjust_roundness,
    OBJECT_OT_mio3p_save_debug_log,
)


def ensure_scene_properties():
    """Register Scene properties idempotently.

    The logging switch now lives in AddonPreferences. Remove the obsolete
    Scene-level property left by earlier versions so the setting is no longer
    stored in individual .blend files.
    """
    if hasattr(bpy.types.Scene, "mio3p_debug_log"):
        try:
            del bpy.types.Scene.mio3p_debug_log
        except Exception:
            pass
    if not hasattr(bpy.types.Scene, "mio3p_curve_collection"):
        bpy.types.Scene.mio3p_curve_collection = PointerProperty(
            name="Curve Collection",
            description="Collection where newly-created controller objects are stored",
            type=bpy.types.Collection,
        )


def register_classes():
    # Remove the retired 1.1.17 normal-LMB interceptor class if it survived an
    # interrupted reload. It is intentionally not registered in this version.
    legacy_priority_operator = getattr(bpy.types, "OBJECT_OT_mio3p_anchor_priority", None)
    if legacy_priority_operator is not None:
        try:
            bpy.utils.unregister_class(legacy_priority_operator)
        except (RuntimeError, ValueError):
            pass

    # Replace stale classes left behind by an interrupted add-on reload. A
    # simple hasattr() check is not sufficient: bpy.types may still expose the
    # previous Python class while its Scene properties have already vanished.
    for cls in _CLASSES:
        existing = getattr(bpy.types, cls.__name__, None)
        if existing is not None:
            try:
                bpy.utils.unregister_class(existing)
            except (RuntimeError, ValueError):
                pass
        bpy.utils.register_class(cls)

    bpy.types.Object.mio3p_live = BoolProperty(
        name="Live Link",
        description="Automatically update the mesh when this curve is edited",
        get=get_live,
        set=set_live,
        default=True,
    )
    bpy.types.Object.mio3p_segments = IntProperty(
        name="Segments",
        description="Spline evaluation resolution (higher = smoother, slightly slower)",
        get=get_segments,
        set=set_segments,
        min=2,
        max=64,
        default=10,
    )
    bpy.types.Object.mio3p_clamp = FloatProperty(
        name="Roundness",
        description="Tangent clamp factor (same meaning as Mio3 Flex Roundness)",
        get=get_clamp,
        set=set_clamp,
        min=0.1,
        max=3.0,
        default=1.2,
    )
    bpy.types.Object.mio3p_append_target = BoolProperty(
        name="Append new splines here",
        description="Route newly-created edge loops into this controller object",
        get=get_append_target,
        set=set_append_target,
        default=False,
    )
    ensure_scene_properties()


def unregister_classes():
    for cls in reversed(_CLASSES):
        existing = getattr(bpy.types, cls.__name__, None)
        if existing is not None:
            try:
                bpy.utils.unregister_class(existing)
            except (RuntimeError, ValueError):
                pass

    for attr in (
        "mio3p_live", "mio3p_segments", "mio3p_clamp",
        "mio3p_append_target",
    ):
        if hasattr(bpy.types.Object, attr):
            delattr(bpy.types.Object, attr)
    if hasattr(bpy.types.Scene, "mio3p_debug_log"):
        del bpy.types.Scene.mio3p_debug_log
    if hasattr(bpy.types.Scene, "mio3p_curve_collection"):
        del bpy.types.Scene.mio3p_curve_collection
