# SPDX-License-Identifier: GPL-3.0-or-later
# Spline utilities adapted from Mio3 Flex (https://github.com/mio3io/mio3_flex)
# Original author: Mio. Kept for exact behavioural match.

import numpy as np
from mathutils import Vector
from collections import deque


def is_closed_loop(vertices):
    first_vert = vertices[0]
    last_vert = vertices[-1]
    for edge in last_vert.link_edges:
        if edge.other_vert(last_vert) == first_vert:
            return True
    return False


def find_edge_loops(selected_verts):
    """Find connected edge loops from selected vertices."""
    loops = []
    unprocessed = set(selected_verts)

    while unprocessed:
        start_vert = min(unprocessed, key=lambda v: v.index)
        loop = []
        queue = deque([start_vert])
        unprocessed.remove(start_vert)

        while queue:
            vert = queue.popleft()
            loop.append(vert)
            for edge in vert.link_edges:
                if not edge.select:
                    continue
                other_vert = edge.other_vert(vert)
                if other_vert in unprocessed:
                    unprocessed.remove(other_vert)
                    queue.append(other_vert)

        if len(loop) >= 2:
            loops.append(loop)

    return loops


def order_vertices(verts):
    """Order vertices along the edge chain. Prefer open ends."""
    start_vert = None
    for v in verts:
        linked_selected = sum(
            1 for e in v.link_edges if e.select and e.other_vert(v) in verts
        )
        if linked_selected == 1:
            start_vert = v
            break

    if not start_vert:
        start_vert = min(verts, key=lambda v: (abs(v.co.x), abs(v.co.y), abs(v.co.z)))

    ordered = [start_vert]
    visited = {start_vert}
    current = start_vert

    while len(ordered) < len(verts):
        found_next = False
        for e in current.link_edges:
            if e.select:
                other = e.other_vert(current)
                if other in verts and other not in visited:
                    ordered.append(other)
                    visited.add(other)
                    current = other
                    found_next = True
                    break
        if not found_next:
            break

    return ordered


def calc_vertex_params(vertices, is_closed=False):
    """
    Compute normalised arc-length parameter t for each vertex
    along the original polyline (same as Mio3 Flex).
    """
    parameters = []
    original_lengths = [0.0]
    total_original_length = 0.0

    for i in range(1, len(vertices)):
        p1 = Vector(vertices[i - 1])
        p2 = Vector(vertices[i])
        edge_len = (p2 - p1).length
        total_original_length += edge_len
        original_lengths.append(total_original_length)

    if is_closed and len(vertices) > 2:
        p1 = Vector(vertices[-1])
        p2 = Vector(vertices[0])
        total_original_length += (p2 - p1).length

    if total_original_length <= 0:
        return [{"t": 0.0} for _ in vertices]

    for i in range(len(vertices)):
        t_param = original_lengths[i] / total_original_length
        parameters.append({"t": t_param})

    return parameters


def calc_control_points(vertices, control_num, is_closed=False, use_density=True):
    """Place control points along the polyline (Mio3 Flex algorithm)."""
    vertices = np.asarray(vertices, dtype=np.float64)

    if is_closed:
        control_num = max(3, control_num)
    else:
        control_num = max(0, (control_num - 2))

    diffs = vertices[1:] - vertices[:-1]
    edge_lengths = np.linalg.norm(diffs, axis=1).tolist()

    if is_closed and len(vertices) > 2:
        edge_lengths.append(float(np.linalg.norm(vertices[0] - vertices[-1])))

    total_length = sum(edge_lengths)
    if total_length <= 0:
        return []

    if use_density and len(edge_lengths) > 0:
        density_bias = 0.8
        density_power = 1
        mean_length = total_length / len(edge_lengths)
        adjusted_lengths = []
        for length in edge_lengths:
            if length <= 0:
                density_scale = 4.0
            else:
                normalized = mean_length / length
                density_scale = float(np.clip(normalized ** density_power, 0.3, 4.0))
            blended = (1.0 - density_bias) + (density_bias * density_scale)
            adjusted_lengths.append(length * blended)
        adjusted_total = sum(adjusted_lengths)
        if adjusted_total <= 0:
            return []
    else:
        adjusted_lengths = edge_lengths[:]
        adjusted_total = total_length

    def lerp_point(i, ratio):
        v1 = vertices[i]
        v2 = vertices[(i + 1) % len(vertices)] if is_closed else vertices[i + 1]
        return tuple((1 - ratio) * v1 + ratio * v2)

    if control_num == 1:
        steps = [adjusted_total / 2]
    else:
        if is_closed:
            step = adjusted_total / control_num
            steps = [step * i for i in range(control_num)]
        else:
            step = adjusted_total / (control_num + 1)
            steps = [step * (i + 1) for i in range(control_num)]

    control_points = []
    if not is_closed:
        control_points.append(tuple(vertices[0]))

    segment_index = 0
    adjusted_distance = 0.0

    for distance in steps:
        while segment_index < len(adjusted_lengths):
            segment_length = adjusted_lengths[segment_index]
            if segment_length <= 1e-9:
                segment_index += 1
                continue
            if adjusted_distance + segment_length >= distance:
                break
            adjusted_distance += segment_length
            segment_index += 1

        if segment_index < len(edge_lengths) and adjusted_lengths[segment_index] > 0:
            local_distance = distance - adjusted_distance
            ratio = max(0.0, min(1.0, local_distance / adjusted_lengths[segment_index]))
            vertex_index = segment_index % len(vertices)
            control_points.append(lerp_point(vertex_index, ratio))

    if not is_closed:
        control_points.append(tuple(vertices[-1]))

    return control_points


def calc_spline_points(control_points, segments=10, is_closed=False, clamp=1.2):
    """Evaluate Catmull-Rom style spline (exact Mio3 Flex algorithm)."""
    if len(control_points) < 2:
        return list(control_points)

    cp = np.asarray(control_points, dtype=np.float64)
    if is_closed:
        cp = np.vstack([cp[-1], cp, cp[:2]])
    else:
        cp = np.vstack([cp[0], cp, cp[-1], cp[-1]])

    def tangent(p_prev, p_next, t):
        return (1 - t) * (p_next - p_prev) * 0.5

    spline_points = []
    ts = np.linspace(0.0, 1.0, segments + 1)
    tension = -1

    for i in range(1, len(cp) - 2):
        p0, p1, p2, p3 = cp[i - 1], cp[i], cp[i + 1], cp[i + 2]

        m1 = tangent(p0, p2, tension)
        m2 = tangent(p1, p3, tension)

        d1 = np.linalg.norm(p2 - p1)
        d0 = np.linalg.norm(p1 - p0)
        max_len1 = clamp * min(d0, d1)
        len_m1 = np.linalg.norm(m1)
        if len_m1 > max_len1 and len_m1 > 0:
            m1 *= max_len1 / len_m1

        d2 = np.linalg.norm(p3 - p2)
        max_len2 = clamp * min(d1, d2)
        len_m2 = np.linalg.norm(m2)
        if len_m2 > max_len2 and len_m2 > 0:
            m2 *= max_len2 / len_m2

        for t in ts[:-1]:
            t2, t3 = t * t, t * t * t
            h00 = 2 * t3 - 3 * t2 + 1
            h10 = t3 - 2 * t2 + t
            h01 = -2 * t3 + 3 * t2
            h11 = t3 - t2
            point = (h00 * p1) + (h10 * m1) + (h01 * p2) + (h11 * m2)
            spline_points.append(tuple(point))

    spline_points.append(tuple(cp[-2]))
    if is_closed:
        spline_points.append(spline_points[0])

    return spline_points



def calc_bezier_handles(control_points, clamp=1.2):
    """Return FREE Bezier handles equivalent to Mio3 Flex's Hermite segments.

    Mio3 Flex evaluates each interval with cubic Hermite interpolation. A cubic
    Hermite segment with endpoint derivatives m1/m2 is exactly the same cubic
    Bezier segment when its handles are P1 + m1/3 and P2 - m2/3. The tangent
    calculation and clamp below intentionally mirror calc_spline_points().
    """
    if len(control_points) < 2:
        return [(tuple(point), tuple(point)) for point in control_points]

    points = np.asarray(control_points, dtype=np.float64)
    # Match the open-curve padding in calc_spline_points exactly.
    padded = np.vstack([points[0], points, points[-1], points[-1]])
    left_handles = [point.copy() for point in points]
    right_handles = [point.copy() for point in points]
    tension = -1

    # The final padded interval is degenerate (last point to itself) and is
    # intentionally omitted; it contributes no length or visible geometry.
    for i in range(1, len(padded) - 3):
        p0, p1, p2, p3 = padded[i - 1], padded[i], padded[i + 1], padded[i + 2]

        m1 = (1.0 - tension) * (p2 - p0) * 0.5
        m2 = (1.0 - tension) * (p3 - p1) * 0.5

        d1 = np.linalg.norm(p2 - p1)
        d0 = np.linalg.norm(p1 - p0)
        max_len1 = clamp * min(d0, d1)
        len_m1 = np.linalg.norm(m1)
        if len_m1 > max_len1 and len_m1 > 0.0:
            m1 *= max_len1 / len_m1

        d2 = np.linalg.norm(p3 - p2)
        max_len2 = clamp * min(d1, d2)
        len_m2 = np.linalg.norm(m2)
        if len_m2 > max_len2 and len_m2 > 0.0:
            m2 *= max_len2 / len_m2

        point_index = i - 1
        right_handles[point_index] = p1 + m1 / 3.0
        left_handles[point_index + 1] = p2 - m2 / 3.0

    # The first point's left handle and the last point's right handle are
    # not used by an open Bezier spline. Mio3 Flex clamps the *active* endpoint
    # tangents to zero, which makes both handles overlap their anchor and can
    # hide the endpoint control in Blender's Edit Mode. Move only these unused
    # handles outward along the endpoint segment: the evaluated curve remains
    # mathematically identical, while the anchor and handle become pickable.
    for next_point in points[1:]:
        first_direction = next_point - points[0]
        if np.linalg.norm(first_direction) > 1e-12:
            left_handles[0] = points[0] - first_direction * 0.30
            break

    for previous_point in reversed(points[:-1]):
        last_direction = points[-1] - previous_point
        if np.linalg.norm(last_direction) > 1e-12:
            right_handles[-1] = points[-1] + last_direction * 0.30
            break

    return [
        (tuple(left_handles[i]), tuple(right_handles[i]))
        for i in range(len(points))
    ]


def calc_bezier_spline_points_from_handles(
    control_points, left_handles, right_handles, segments=10
):
    """Sample native cubic Bezier segments using their actual anchor/handle data."""
    if len(control_points) < 2:
        return list(control_points)

    points = [np.asarray(point, dtype=np.float64) for point in control_points]
    left = [np.asarray(point, dtype=np.float64) for point in left_handles]
    right = [np.asarray(point, dtype=np.float64) for point in right_handles]
    if not (len(points) == len(left) == len(right)):
        raise ValueError("Bezier anchors and handles must have matching lengths")

    segments = max(2, int(segments))
    ts = np.linspace(0.0, 1.0, segments + 1)
    result = []

    for i in range(len(points) - 1):
        p0 = points[i]
        p3 = points[i + 1]
        p1 = right[i]
        p2 = left[i + 1]
        for t in ts[:-1]:
            one_minus_t = 1.0 - t
            point = (
                (one_minus_t ** 3) * p0
                + (3.0 * one_minus_t * one_minus_t * t) * p1
                + (3.0 * one_minus_t * t * t) * p2
                + (t ** 3) * p3
            )
            result.append(tuple(point))

    result.append(tuple(points[-1]))
    return result


def place_vertices_on_polyline(spline_points, vertex_params, fallback=None):
    """Place mesh vertices by normalized arc length on a sampled spline path."""
    if len(spline_points) < 2:
        fallback = fallback or spline_points or [(0.0, 0.0, 0.0)]
        return [Vector(fallback[0])] * len(vertex_params)

    cumulative = [0.0]
    for a, b in zip(spline_points[:-1], spline_points[1:]):
        cumulative.append(cumulative[-1] + (Vector(b) - Vector(a)).length)
    total = cumulative[-1] or 1e-9

    positions = []
    for param in vertex_params:
        target = total * param["t"]
        segment_index = len(cumulative) - 2
        for i in range(1, len(cumulative)):
            if target <= cumulative[i]:
                segment_index = i - 1
                break

        start_len = cumulative[segment_index]
        end_len = cumulative[segment_index + 1]
        segment_len = end_len - start_len or 1e-9
        local_t = (target - start_len) / segment_len
        p1 = Vector(spline_points[segment_index])
        p2 = Vector(spline_points[segment_index + 1])
        positions.append(p1.lerp(p2, local_t))

    return positions

def place_vertices_on_spline(control_points, vertex_params, segments=10, is_closed=False, clamp=1.2):
    """
    Evaluate spline from control_points and return world positions
    for each vertex_param (list of {"t": float}).
    """
    spline_points = calc_spline_points(control_points, segments, is_closed, clamp)
    if len(spline_points) < 2:
        return [Vector(control_points[0])] * len(vertex_params)

    cumulative = [0.0]
    for a, b in zip(spline_points[:-1], spline_points[1:]):
        cumulative.append(cumulative[-1] + (Vector(b) - Vector(a)).length)
    total = cumulative[-1] or 1e-9

    positions = []
    for param in vertex_params:
        target = total * param["t"]
        seg = 0
        for i in range(1, len(cumulative)):
            if target <= cumulative[i]:
                seg = i - 1
                break
        p1_len = cumulative[seg]
        p2_len = cumulative[seg + 1]
        seg_len = p2_len - p1_len or 1e-9
        local_t = (target - p1_len) / seg_len
        p1 = Vector(spline_points[seg])
        p2 = Vector(spline_points[seg + 1])
        positions.append(p1.lerp(p2, local_t))

    return positions
