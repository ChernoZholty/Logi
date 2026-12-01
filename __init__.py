# SPDX-License-Identifier: GPL-3.0-or-later

bl_info = {
    "name": "Mio3 Flex - Persistent Curves",
    "author": "Mio3 Flex Persistent Curves contributors",
    "version": (1, 1, 20),
    "blender": (4, 2, 0),
    "location": "View3D > Sidebar > Mio3",
    "description": "Persistent native Curve controllers for edge loops with per-curve resolution and live mesh sync (compatible with Mio3 Flex workflow)",
    "category": "Mesh",
    "doc_url": "",
}

import bpy
from . import core



def _update_debug_log_preference(self, context):
    if self.debug_log_enabled:
        core.clear_debug_log()
        core.debug_log("DEBUG LOG ENABLED FROM ADD-ON PREFERENCES")


def _update_viewport_preferences(self, context):
    """Redraw every 3D View immediately after a viewport preference changes."""
    wm = getattr(context, "window_manager", None) if context else None
    if wm is None:
        return
    for window in wm.windows:
        screen = getattr(window, "screen", None)
        if screen is None:
            continue
        for area in screen.areas:
            if area.type == 'VIEW_3D':
                area.tag_redraw()


class MIO3P_AddonPreferences(bpy.types.AddonPreferences):
    bl_idname = __package__

    debug_log_enabled: bpy.props.BoolProperty(
        name="Enable Diagnostic Logging",
        description="Write diagnostic information to a log file while troubleshooting",
        default=False,
        update=_update_debug_log_preference,
    )
    controller_line_color: bpy.props.FloatVectorProperty(
        name="Controller Curves",
        description="Viewport overlay color for Mio3 Flex controller spline lines",
        subtype='COLOR', size=4, min=0.0, max=1.0,
        default=(0.035, 0.72, 0.66, 1.0),
        update=_update_viewport_preferences,
    )
    anchor_point_color: bpy.props.FloatVectorProperty(
        name="Unselected Control Points",
        description="Viewport overlay color for unselected controller anchors",
        subtype='COLOR', size=4, min=0.0, max=1.0,
        default=(0.26, 0.96, 0.86, 1.0),
        update=_update_viewport_preferences,
    )
    anchor_selected_color: bpy.props.FloatVectorProperty(
        name="Selected Control Points",
        description="Viewport overlay color for selected controller anchors",
        subtype='COLOR', size=4, min=0.0, max=1.0,
        default=(1.0, 0.58, 0.12, 1.0),
        update=_update_viewport_preferences,
    )
    weld_point_color: bpy.props.FloatVectorProperty(
        name="Welded Control Points",
        description="Viewport overlay color for unselected welded controller anchors",
        subtype='COLOR', size=4, min=0.0, max=1.0,
        default=(0.92, 0.35, 0.95, 1.0),
        update=_update_viewport_preferences,
    )
    weld_selected_color: bpy.props.FloatVectorProperty(
        name="Selected Welded Points",
        description="Viewport overlay color for selected welded controller anchors",
        subtype='COLOR', size=4, min=0.0, max=1.0,
        default=(1.0, 0.22, 0.55, 1.0),
        update=_update_viewport_preferences,
    )
    hide_curve_handles: bpy.props.BoolProperty(
        name="Hide Curve Handles",
        description="Hide native Bezier handles while editing Mio3 controller curves (uncheck to show Blender handles again)",
        default=True,
        update=_update_viewport_preferences,
    )
    controller_line_thickness: bpy.props.FloatProperty(
        name="Line Thickness",
        description="Thickness of the controller spline overlay in pixels",
        default=2.0, min=0.5, max=8.0, precision=1,
        update=_update_viewport_preferences,
    )
    controller_point_size: bpy.props.FloatProperty(
        name="Control Point Size",
        description="World-space diameter of controller point markers; markers get smaller as you zoom out",
        default=0.06, min=0.001, max=2.0, precision=3,
        update=_update_viewport_preferences,
    )
    controller_point_shape: bpy.props.EnumProperty(
        name="Control Point Shape",
        description="Shape used for controller point markers",
        items=(
            ('BLENDER', "Blender", "Round marker with a contrasting outline"),
            ('SQUARE', "Square", "Square marker"),
            ('CIRCLE', "Circle", "Filled circle marker"),
        ),
        default='BLENDER',
        update=_update_viewport_preferences,
    )

    def draw(self, context):
        layout = self.layout
        layout.separator()
        layout.label(text="Viewport Controller Colors")
        layout.prop(self, "controller_line_color")
        layout.prop(self, "anchor_point_color")
        layout.prop(self, "anchor_selected_color")
        layout.prop(self, "weld_point_color")
        layout.prop(self, "weld_selected_color")
        layout.separator()
        layout.label(text="Viewport Controller Display")
        layout.prop(self, "hide_curve_handles")
        layout.prop(self, "controller_line_thickness")
        layout.prop(self, "controller_point_size")
        layout.prop(self, "controller_point_shape")
        layout.separator()
        layout.prop(self, "debug_log_enabled")
        if self.debug_log_enabled:
            layout.operator(
                "object.mio3p_save_debug_log",
                text="Save Debug Log",
                icon='FILE_TEXT',
            )
            layout.label(text="Reproduce the issue, then save and send the log.", icon='INFO')
        else:
            layout.label(text="Diagnostic logging is disabled by default.", icon='INFO')



def _draw_controller_groups(body, groups):
    row = body.row(align=True)
    row.operator("object.mio3p_create_group", text="Create Group", icon='ADD')

    if not groups:
        body.label(text="No controller groups yet", icon='INFO')
        return

    body.separator()
    for controller in groups:
        row = body.row(align=True)
        has_target = core._peek_target(controller) is not None
        row.enabled = True
        toggle = row.row(align=True)
        toggle.enabled = has_target
        toggle.prop(controller, "mio3p_append_target", text="")
        select_op = row.operator(
            "object.mio3p_select_controller",
            text=controller.name,
            icon='CURVE_DATA',
        )
        select_op.controller_name = controller.name
        move_op = row.operator(
            "object.mio3p_move_selected_to_group",
            text="",
            icon='TRIA_RIGHT',
        )
        move_op.group_name = controller.name


class MIO3P_PT_panel(bpy.types.Panel):
    bl_label = "Mio3 Flex - Persistent"
    bl_idname = "MIO3P_PT_panel"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = 'Mio3'

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        if obj is None:
            return False
        if obj.type == 'MESH':
            return True
        return core._is_controller(obj)

    def draw(self, context):
        layout = self.layout
        obj = context.active_object

        if obj.type == 'MESH':
            header, body = layout.panel("MIO3P_MESH_CREATE", default_closed=False)
            header.label(text="Create Curves", icon='CURVE_DATA')
            if body is not None:
                body.prop(context.scene, "mio3p_curve_collection", text="New Objects Collection")
                body.operator(
                    "object.mio3p_create_from_selection",
                    text="Create from Selection",
                    icon='CURVE_BEZCURVE',
                )

            linked = core.controllers_for_target(obj)
            header, body = layout.panel("MIO3P_MESH_SPLINES", default_closed=False)
            header.label(text=f"Splines ({len(linked)})", icon='OUTLINER_OB_CURVE')
            if body is not None:
                _draw_controller_groups(body, linked)
                if linked:
                    body.separator()
                    body.operator(
                        "object.mio3p_select_controllers",
                        text="Select All Groups",
                        icon='RESTRICT_SELECT_OFF',
                    )
                    body.operator(
                        "object.mio3p_detach",
                        text="Detach All Links",
                        icon='UNLINKED',
                    )

            header, body = layout.panel("MIO3P_MESH_HELP", default_closed=True)
            header.label(text="Help & Info", icon='INFO')
            if body is not None:
                body.label(text="Select an open Edge Loop on the mesh.")
                body.label(text="Each group is one Curve object containing one or more splines.")
                body.label(text="Create a group, select other controller objects, then click its right arrow to move them in.")
                body.label(text="The checked group receives newly created splines.")
            return

        # Controller selected.
        header, body = layout.panel("MIO3P_CONTROLLER_SETTINGS", default_closed=False)
        header.label(text="Controller Settings", icon='CURVE_DATA')
        if body is not None:
            body.prop(context.scene, "mio3p_curve_collection", text="New Objects Collection")
            body.label(text=f"Splines in this object: {len(obj.data.splines)}")
            body.prop(obj, "mio3p_live", text="Live Link")
            body.prop(obj, "mio3p_segments", text="Segments")
            body.prop(obj, "mio3p_clamp", text="Roundness")

        related_groups = core.controllers_for_controller(obj)
        header, body = layout.panel("MIO3P_CONTROLLER_SPLINES", default_closed=False)
        header.label(text=f"Splines ({len(related_groups)})", icon='OUTLINER_OB_CURVE')
        if body is not None:
            _draw_controller_groups(body, related_groups)

        selected_points = core.selected_controller_points(context) if obj.mode == 'EDIT' else []
        selected_weld_groups = core.selected_weld_group_ids(context) if obj.mode == 'EDIT' else set()
        welded_entries = core.welded_members_for_controller(obj)
        if obj.mode == 'EDIT' or welded_entries:
            header, body = layout.panel(
                "MIO3P_CONTROLLER_WELDING",
                default_closed=not (len(selected_points) >= 2 or bool(welded_entries) or bool(selected_weld_groups)),
            )
            header_text = f"Welding · Selected {len(selected_weld_groups)}" if selected_weld_groups else "Welding"
            header.label(text=header_text, icon='AUTOMERGE_ON')
            if body is not None:
                if len(selected_points) >= 2:
                    body.label(text=f"Selected points: {len(selected_points)}")
                    body.operator(
                        "object.mio3p_weld_points",
                        text="Weld Selected Points",
                        icon='AUTOMERGE_ON',
                    )

                if welded_entries:
                    body.separator()
                    body.label(text="Welded Points")
                    if selected_weld_groups:
                        body.label(text="Selected weld groups are highlighted", icon='CHECKMARK')
                    for entry in welded_entries:
                        is_selected_weld = entry["group_id"] in selected_weld_groups
                        row = body.row(align=True)
                        row.alert = is_selected_weld
                        row.label(
                            text=f"Spline {entry['spline_index'] + 1} · Point {entry['point_index'] + 1}",
                            icon='CHECKMARK' if is_selected_weld else 'DOT',
                        )
                        unweld = row.operator(
                            "object.mio3p_unweld_point",
                            text="Unweld",
                            icon='UNLINKED',
                        )
                        unweld.object_uuid = str(obj.get(core.OBJECT_UUID_KEY, ""))
                        unweld.spline_index = entry["spline_index"]
                        unweld.point_index = entry["point_index"]
                        unweld.group_id = entry["group_id"]

        header, body = layout.panel("MIO3P_CONTROLLER_MESH", default_closed=True)
        header.label(text="Mesh Actions", icon='OUTLINER_OB_MESH')
        if body is not None:
            row = body.row(align=True)
            row.operator("object.mio3p_sync", text="Sync", icon='FILE_REFRESH')
            row.operator("object.mio3p_edit_mesh", text="Edit Mesh", icon='OUTLINER_OB_MESH')

        header, body = layout.panel("MIO3P_CONTROLLER_LINKS", default_closed=True)
        header.label(text="Link Management", icon='LINKED')
        if body is not None:
            body.operator("object.mio3p_detach", text="Detach Link", icon='UNLINKED')
            body.operator("object.mio3p_remove_controller", text="Delete Controller", icon='TRASH')

        header, body = layout.panel("MIO3P_CONTROLLER_HELP", default_closed=True)
        header.label(text="Help & Info", icon='INFO')
        if body is not None:
            body.label(text="Alt+LMB selects the nearest endpoint anchor", icon='MOUSE_LMB')
            body.label(text="LMB and Shift+LMB use Blender's native curve selection")
            body.label(text="G — move controller points")
            body.label(text="Alt+S — adjust Mio3 Flex Roundness")
            body.label(text="All splines in one group share Segments and Roundness.")
            body.label(text="The arrow beside a group moves selected controller objects into it.")
            body.label(text="A moved controller object is removed after its splines and links are transferred.")
            body.separator()
            body.label(text="Select two or more Bezier anchors and use Weld.")
            body.label(text="Use Unweld beside a welded point to remove its link.")



def _replace_registered_class(cls):
    existing = getattr(bpy.types, cls.__name__, None)
    if existing is not None:
        try:
            bpy.utils.unregister_class(existing)
        except (RuntimeError, ValueError):
            pass
    bpy.utils.register_class(cls)


def register():
    print("[Mio3 Persistent Curves] register()")
    core.register_classes()
    _replace_registered_class(MIO3P_AddonPreferences)
    # Drop a stale panel class from a previous module instance before
    # registering this version. Otherwise Blender may keep executing its old
    # draw() method even though the add-on source has been updated.
    _replace_registered_class(MIO3P_PT_panel)
    core.register_handlers()
    core.register_keymaps()
    print("[Mio3 Persistent Curves] ready")


def unregister():
    print("[Mio3 Persistent Curves] unregister()")
    core.unregister_keymaps()
    core.unregister_handlers()
    for cls in (MIO3P_PT_panel, MIO3P_AddonPreferences):
        existing = getattr(bpy.types, cls.__name__, None)
        if existing is not None:
            try:
                bpy.utils.unregister_class(existing)
            except (RuntimeError, ValueError):
                pass
    core.unregister_classes()


if __name__ == "__main__":
    register()
