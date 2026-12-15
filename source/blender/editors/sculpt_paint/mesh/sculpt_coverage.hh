/* SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include "BKE_idprop.hh"
#include "BKE_image.hh"
#include "BKE_main.hh"
#include "BKE_material.hh"
#include "BKE_mesh.hh"
#include "BLI_map.hh"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"
#include "DNA_image_types.h"
#include "DNA_material_types.h"
#include "IMB_imbuf.hh"
#include "IMB_imbuf_types.hh"
#include "IMB_partial_update.hh"
#include "WM_api.hh"
#include "WM_types.hh"

namespace blender::ed::sculpt_paint::undo {

/* Paint coverage, never pigment. Native Paint Stack canvases use straight
 * byte alpha. Retain the exact previous byte for each touched texel. */
struct CoveragePass {
  struct Tile {
    int number, width, height;
    Vector<int> pixels;
    Vector<uchar> alpha;
  };
  Vector<Tile> tiles;
  unsigned int uid = 0;

  static void finish(Image &image, ImBuf &buffer)
  {
    IMB_mark_dirty(&buffer);
    IMB_partial_update_mark_full(&buffer);
    WM_main_add_notifier(NC_IMAGE | NA_EDITED, &image);
  }

  void swap(Main &bmain)
  {
    if (!uid) {
      return;
    }
    for (Image &image : bmain.images) {
      if (image.id.session_uid != uid) {
        continue;
      }
      for (Tile &tile : tiles) {
        ImageUser user{};
        user.tile = tile.number;
        void *lock = nullptr;
        ImBuf *buffer = BKE_image_acquire_ibuf(&image, &user, &lock);
        if (buffer && buffer->x == tile.width && buffer->y == tile.height &&
            buffer->byte_buffer.data && !buffer->float_buffer.data)
        {
          uchar *pixels = buffer->byte_data_for_write();
          for (int i : tile.pixels.index_range()) {
            std::swap(pixels[int64_t(tile.pixels[i]) * 4 + 3], tile.alpha[i]);
          }
          finish(image, *buffer);
        }
        BKE_image_release_ibuf(&image, buffer, lock);
      }
      break;
    }
  }

  void paint(Image &image, const Mesh &mesh, const Set<int> &faces, const Map<int, float> &weights)
  {
    const auto uv = mesh.attributes().lookup<float2>(mesh.active_or_default_uv_map_name(),
                                                     bke::AttrDomain::Corner);
    if (!uv || faces.is_empty()) {
      return;
    }
    const auto tris = mesh.corner_tris();
    const auto corners = mesh.corner_verts();
    const auto ranges = mesh.faces();
    for (const ImageTile &source : image.tiles) {
      ImageUser user{};
      user.tile = source.tile_number;
      void *lock = nullptr;
      ImBuf *buffer = BKE_image_acquire_ibuf(&image, &user, &lock);
      if (!buffer || !buffer->byte_buffer.data || buffer->float_buffer.data ||
          int64_t(buffer->x) * buffer->y > INT_MAX)
      {
        BKE_image_release_ibuf(&image, buffer, lock);
        continue;
      }
      Tile tile{user.tile, buffer->x, buffer->y, {}, {}};
      const int number = tile.number - 1001;
      const float2 origin(number % 10, number / 10);
      const float2 scale(tile.width, tile.height);
      /* Lazily allocate 32x32 blocks. A large UV island should not
       * require a hash-table entry for every single texel. */
      constexpr int side = 32;
      const int columns = (tile.width + side - 1) / side;
      Map<int, Array<float, 0>> blocks;
      for (const int face : faces) {
        for (const int tri : bke::mesh::face_triangles_range(ranges, face)) {
          const int3 ids = tris[tri];
          const float2 a = (uv.varray[ids.x] - origin) * scale;
          const float2 b = (uv.varray[ids.y] - origin) * scale;
          const float2 c = (uv.varray[ids.z] - origin) * scale;
          const float2 ab = b - a, ac = c - a;
          auto cross = [](const float2 p, const float2 q) { return p.x * q.y - p.y * q.x; };
          const float det = cross(ab, ac);
          if (!std::isfinite(det) || std::abs(det) < 1e-8f) {
            continue;
          }
          const float2 lower = math::min(a, math::min(b, c));
          const float2 upper = math::max(a, math::max(b, c));
          const int2 lo(math::clamp(math::floor(lower), float2(0), scale));
          const int2 hi(math::clamp(math::ceil(upper), float2(0), scale));
          const float wa = weights.lookup_default(corners[ids.x], 0);
          const float wb = weights.lookup_default(corners[ids.y], 0);
          const float wc = weights.lookup_default(corners[ids.z], 0);
          for (int y = lo.y; y < hi.y; y++) {
            for (int x = lo.x; x < hi.x; x++) {
              const float2 p = float2(x + .5f, y + .5f) - a;
              const float u = cross(p, ac) / det, v = cross(ab, p) / det;
              if (u >= 0 && v >= 0 && u + v <= 1) {
                const int key = (y / side) * columns + x / side;
                auto &block = blocks.lookup_or_add_cb(
                    key, []() { return Array<float, 0>(side * side, 0.0f); });
                float &alpha = block[(y % side) * side + x % side];
                alpha = std::max(alpha, (1 - u - v) * wa + u * wb + v * wc);
              }
            }
          }
        }
      }
      if (!blocks.is_empty()) {
        uchar *pixels = buffer->byte_data_for_write();
        for (auto block : blocks.items()) {
          const int ox = (block.key % columns) * side;
          const int oy = (block.key / columns) * side;
          for (const int j : block.value.index_range()) {
            const float factor = block.value[j];
            if (factor <= 0) {
              continue;
            }
            const int index = (oy + j / side) * tile.width + ox + j % side;
            uchar &alpha = pixels[int64_t(index) * 4 + 3];
            const uchar value = uchar(std::round(alpha + (255 - alpha) * std::min(factor, 1.0f)));
            if (value != alpha) {
              tile.pixels.append(index);
              tile.alpha.append(alpha);
              alpha = value;
            }
          }
        }
      }
      if (!tile.pixels.is_empty()) {
        uid = image.id.session_uid;
        tiles.append(std::move(tile));
        finish(image, *buffer);
      }
      BKE_image_release_ibuf(&image, buffer, lock);
    }
  }
};
}  // namespace blender::ed::sculpt_paint::undo
