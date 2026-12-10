/* SPDX-FileCopyrightText: 2001-2002 NaN Holding BV. All rights reserved.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edtransform
 */

#include "BLI_math_matrix_types.hh"
#include "BLI_math_vector_c.hh"

#include "BKE_nla.hh"

#include "DNA_space_types.h"

#include "ED_markers.hh"
#include "ED_time_scrub_ui.hh"

#include "transform.hh"
#include "transform_snap.hh"

namespace blender::ed::transform {

/* -------------------------------------------------------------------- */
/** \name Snapping in Anim Editors
 * \{ */

static bool use_playhead_interval_for_keyframe_move(const TransInfo &t)
{
  if (!transform_snap_is_active(&t) || !ED_time_snap_frame_is_enabled(*t.scene)) {
    return false;
  }
  if (t.spacetype == SPACE_ACTION) {
    return t.mode == TFM_TIME_TRANSLATE;
  }
  return t.spacetype == SPACE_GRAPH && t.mode == TFM_TRANSLATION &&
         reinterpret_cast<const SpaceGraph *>(t.area->spacedata.first())->mode == SIPO_MODE_ANIMATION;
}

void snapFrameTransform(TransInfo *t,
                        const eSnapMode snap_mode,
                        const float val_initial,
                        const float val_final,
                        float *r_val_final)
{
  float deltax = val_final - val_initial;
  /* This is needed for the FPS macro. */
  const Scene *scene = t->scene;
  const eSnapFlag snap_flag = t->tsnap.flag;

  switch (snap_mode) {
    case SCE_SNAP_TO_FRAME: {
      if (use_playhead_interval_for_keyframe_move(*t)) {
        /* A value-only edit in the Graph Editor must keep the original key time. */
        *r_val_final = val_final == val_initial ?
                           val_initial :
                           float(ED_time_snap_frame(
                               *scene, val_final, PlayheadSnapDirection::Nearest));
      }
      else if (snap_flag & SCE_SNAP_ABS_TIME_STEP) {
        *r_val_final = floorf(val_final + 0.5f);
      }
      else {
        deltax = floorf(deltax + 0.5f);
        *r_val_final = val_initial + deltax;
      }
      break;
    }
    case SCE_SNAP_TO_SECOND: {
      if (snap_flag & SCE_SNAP_ABS_TIME_STEP) {
        *r_val_final = floorf((val_final / scene->frames_per_second()) + 0.5) *
                       scene->frames_per_second();
      }
      else {
        deltax = float(floor((deltax / scene->frames_per_second()) + 0.5) *
                       scene->frames_per_second());
        *r_val_final = val_initial + deltax;
      }
      break;
    }
    case SCE_SNAP_TO_MARKERS: {
      /* Snap to nearest marker. */
      /* TODO: need some more careful checks for where data comes from. */
      const float nearest_marker_time = float(
          ED_markers_find_nearest_marker_time(&t->scene->markers, val_final));
      *r_val_final = nearest_marker_time;
      break;
    }
    default: {
      *r_val_final = val_final;
      break;
    }
  }
}

static void transform_snap_anim_flush_data_ex(
    TransInfo *t, TransData *td, float val, const eSnapMode snap_mode, float *r_val_final)
{
  BLI_assert(t->tsnap.flag);

  float ival = td->iloc[0];

  AnimData *adt = nullptr;
  if (!ELEM(t->spacetype, SPACE_NLA, SPACE_SEQ) && !(td->flag & TD_GREASE_PENCIL_FRAME)) {
    /* #TD_GREASE_PENCIL_FRAME stores #bke::greasepencil::Layer* in
     * `td->extra`, and not the #AnimData. */
    adt = static_cast<AnimData *>(td->extra);
  }

  /* Convert from action time to scene time for snapping. */
  if (adt) {
    const float scene_initial = BKE_nla_tweakedit_remap(adt, ival, NLATIME_CONVERT_MAP);
    if (snap_mode == SCE_SNAP_TO_FRAME && use_playhead_interval_for_keyframe_move(*t)) {
      /* Time Translate adds the mouse delta in scene frames to the action-local key. */
      val = scene_initial + (val - ival);
    }
    else {
      val = BKE_nla_tweakedit_remap(adt, val, NLATIME_CONVERT_MAP);
    }
    ival = scene_initial;
  }

  snapFrameTransform(t, snap_mode, ival, val, &val);

  /* Store the result in action time. */
  if (adt) {
    val = BKE_nla_tweakedit_remap(adt, val, NLATIME_CONVERT_UNMAP);
  }

  *r_val_final = val;
}

void transform_snap_anim_flush_data(TransInfo *t,
                                    TransData *td,
                                    const eSnapMode snap_mode,
                                    float *r_val_final)
{
  transform_snap_anim_flush_data_ex(t, td, td->loc[0], snap_mode, r_val_final);
}

eSnapMode transform_snap_anim_mode_with_invert(const TransInfo &t)
{
  eSnapMode snap_mode = t.tsnap.mode;
  if (t.modifiers & MOD_SNAP_INVERT) {
    /* Ctrl swaps frame and second targets during Dope Sheet and NLA transforms. */
    if (snap_mode & SCE_SNAP_TO_FRAME) {
      snap_mode &= ~SCE_SNAP_TO_FRAME;
      snap_mode |= SCE_SNAP_TO_SECOND;
    }
    else if (snap_mode & SCE_SNAP_TO_SECOND) {
      snap_mode &= ~SCE_SNAP_TO_SECOND;
      snap_mode |= SCE_SNAP_TO_FRAME;
    }
  }
  return snap_mode;
}

/* WORKAROUND: The source position is based on the transformed elements.
 * However, at this stage, the transformation has not yet been applied.
 * So apply the transformation here. */
static float2 nla_transform_apply(TransInfo *t, const float *vec, const float2 &ival)
{
  float4x4 mat = float4x4::identity();

  float values_final_prev[4];
  const size_t values_final_size = sizeof(*t->values_final) * size_t(t->idx_max + 1);
  memcpy(values_final_prev, t->values_final, values_final_size);
  memcpy(t->values_final, vec, values_final_size);

  mat[3][0] = ival[0];
  mat[3][1] = ival[1];
  transform_apply_matrix(t, mat.ptr());

  memcpy(t->values_final, values_final_prev, values_final_size);

  return mat.location().xy();
}

bool transform_snap_nla_calc(TransInfo *t, float *vec)
{
  TransDataContainer *tc = TRANS_DATA_CONTAINER_FIRST_SINGLE(t);

  const eSnapMode snap_mode = transform_snap_anim_mode_with_invert(*t);

  float best_dist = FLT_MAX;
  float2 best_source = float2(0);
  float2 best_target = float2(0);
  bool found = false;

  for (int i = 0; i < tc->data_len; i++) {
    TransData *td = &tc->data[i];
    float2 snap_source = td->iloc;
    float2 snap_target = nla_transform_apply(t, vec, snap_source);

    transform_snap_anim_flush_data_ex(t, td, snap_target[0], snap_mode, &snap_target[0]);
    const int dist = abs(snap_target[0] - snap_source[0]);
    if (dist < best_dist) {
      if (dist != 0) {
        /* Prioritize non-zero dist for scale. */
        best_dist = dist;
      }
      else if (found) {
        continue;
      }
      best_source = snap_source;
      best_target = snap_target;
      found = true;
    }
  }

  copy_v2_v2(t->tsnap.snap_source, best_source);
  copy_v2_v2(t->tsnap.snap_target, best_target);
  return found;
}

/** \} */

}  // namespace blender::ed::transform
