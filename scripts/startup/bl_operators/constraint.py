# SPDX-FileCopyrightText: 2018-2023 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

from __future__ import annotations

from bpy.types import (
    Operator,
)
from bpy.props import (
    BoolProperty,
    IntProperty,
)


class CONSTRAINT_OT_add_target(Operator):
    """Add a target to the constraint"""
    bl_idname = "constraint.add_target"
    bl_label = "Add Target"
    bl_options = {'UNDO', 'INTERNAL'}

    @classmethod
    def poll(cls, context):
        constraint = getattr(context, "constraint", None)
        return constraint

    def execute(self, context):
        context.constraint.targets.new()
        return {'FINISHED'}


class CONSTRAINT_OT_remove_target(Operator):
    """Remove the target from the constraint"""
    bl_idname = "constraint.remove_target"
    bl_label = "Remove Target"
    bl_options = {'UNDO', 'INTERNAL'}

    index: IntProperty()

    @classmethod
    def poll(cls, context):
        constraint = getattr(context, "constraint", None)
        return constraint

    def execute(self, context):
        tgts = context.constraint.targets
        tgts.remove(tgts[self.index])
        return {'FINISHED'}


class CONSTRAINT_OT_normalize_target_weights(Operator):
    """Normalize weights of all target bones"""
    bl_idname = "constraint.normalize_target_weights"
    bl_label = "Normalize Weights"
    bl_options = {'UNDO', 'INTERNAL'}

    @classmethod
    def poll(cls, context):
        constraint = getattr(context, "constraint", None)
        return constraint

    def execute(self, context):
        tgts = context.constraint.targets
        total = sum(t.weight for t in tgts)

        if total > 0:
            for t in tgts:
                t.weight = t.weight / total

        return {'FINISHED'}


class CONSTRAINT_OT_disable_keep_transform(Operator):
    """Set the influence of this constraint to zero while """ \
        """trying to maintain the object's transformation. Other active """ \
        """constraints can still influence the final transformation"""

    bl_idname = "constraint.disable_keep_transform"
    bl_label = "Disable and Keep Transform"
    bl_options = {'UNDO', 'INTERNAL'}

    @classmethod
    def poll(cls, context):
        constraint = getattr(context, "constraint", None)
        return constraint and constraint.influence > 0.0

    def execute(self, context):
        """Disable constraint while maintaining the visual transform"""

        # This works most of the time, but when there are multiple constraints active
        # there could still be one that overrides the visual transform.
        #
        # Note that executing this operator and then increasing the constraint
        # influence may move the object; this happens when the constraint is
        # additive rather than replacing the transform entirely.

        # Get the matrix in world space.
        is_bone_constraint = context.space_data.context == 'BONE_CONSTRAINT'
        ob = context.object
        if is_bone_constraint:
            bone = context.pose_bone
            mat = ob.matrix_world @ bone.matrix
        else:
            mat = ob.matrix_world

        context.constraint.influence = 0.0

        # Set the matrix.
        if is_bone_constraint:
            bone.matrix = ob.matrix_world.inverted() @ mat
        else:
            ob.matrix_world = mat

        return {'FINISHED'}


class CONSTRAINT_OT_jiggle_selected(Operator):
    """Copy motion settings to selected bones on this rig, skipping bones that already have Jiggle"""
    bl_idname = "constraint.jiggle_selected"
    bl_label = "Add Jiggle to Selected Bones"
    bl_options = {'UNDO'}

    match_sag: BoolProperty(
        name="Compensate for Bone Length",
        description="Adjust stiffness to give unloaded bones similar sag under gravity",
        default=True,
    )

    @classmethod
    def poll(cls, context):
        con = getattr(context, "constraint", None)
        return (context.mode == 'POSE' and con is not None and con.type == 'JIGGLE' and
                context.active_pose_bone is not None and con in context.active_pose_bone.constraints[:])

    def invoke(self, context, event):
        return context.window_manager.invoke_props_dialog(self)

    def execute(self, context):
        source = context.constraint
        reference = context.active_pose_bone.bone.length
        count = 0
        for bone in context.selected_pose_bones or ():
            if bone.id_data != source.id_data or any(c.type == 'JIGGLE' for c in bone.constraints):
                continue
            con = bone.constraints.new('JIGGLE')
            for name in ("damping", "gravity", "mass", "use_world", "joint", "max_angle",
                         "use_frequency", "frequency", "damping_ratio", "max_twist"):
                setattr(con, name, getattr(source, name))
            if source.use_frequency and self.match_sag and bone.bone.length > 0.0:
                con.frequency *= (reference / bone.bone.length) ** 0.5
            strength = source.stiffness
            if self.match_sag and 0.0 < strength < 1.0 and reference > 0.0:
                # The spring scales as length squared times s / (1 - s),
                # while the torque from gravity scales linearly with length.
                strength /= strength + (1.0 - strength) * bone.bone.length / reference
            con.stiffness = strength
            count += 1
        if not count:
            self.report({'WARNING'}, "Select other bones without Jiggle on this armature")
            return {'CANCELLED'}
        return {'FINISHED'}


classes = (
    CONSTRAINT_OT_jiggle_selected,
    CONSTRAINT_OT_add_target,
    CONSTRAINT_OT_remove_target,
    CONSTRAINT_OT_normalize_target_weights,
    CONSTRAINT_OT_disable_keep_transform,
)
