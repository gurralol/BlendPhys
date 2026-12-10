/* SPDX-FileCopyrightText: 2025 Blender Foundation
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edinterface
 */

#include <fmt/format.h>

#include "BKE_context.hh"
#include "BKE_key.hh"
#include "BKE_library.hh"
#include "BKE_object.hh"

#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLT_translation.hh"

#include "UI_interface_layout.hh"
#include "UI_tree_view.hh"

#include "RNA_access.hh"
#include "RNA_prototypes.hh"

#include "DEG_depsgraph.hh"

#include "DEG_depsgraph_build.hh"
#include "DNA_key_types.h"

#include "WM_api.hh"
#include "WM_types.hh"

#include "ED_object.hh"
#include "ED_undo.hh"

namespace blender::ed::object::shapekey {

class ShapeKeyTreeView : public ui::AbstractTreeView {
 protected:
  Object &object_;

 public:
  ShapeKeyTreeView(Object &ob) : object_(ob) {}

  void build_tree() override;
};

struct ShapeKey {
  Object *object;
  Key *key;
  KeyBlock *kb;
  int index;
};

class ShapeKeyDragController : public ui::AbstractViewItemDragController {
 private:
  ShapeKey drag_key_;

 public:
  ShapeKeyDragController(ShapeKeyTreeView &view, ShapeKey drag_key)
      : AbstractViewItemDragController(view), drag_key_(drag_key)
  {
  }

  std::optional<eWM_DragDataType> get_drag_type() const override
  {
    return WM_DRAG_SHAPE_KEY;
  }

  void *create_drag_data() const override
  {
    Vector<KeyBlock *> keys;
    if (shape_key_is_selected(*drag_key_.object, *drag_key_.kb, drag_key_.index)) {
      for (const auto [index, kb] : drag_key_.key->block.enumerate()) {
        if (index != 0 && shape_key_is_selected(*drag_key_.object, kb, index)) {
          keys.append(&kb);
        }
      }
    }
    else {
      keys.append(drag_key_.kb);
    }
    keys.append(nullptr);
    KeyBlock **data = MEM_new_array_uninitialized<KeyBlock *>(keys.size(), __func__);
    MutableSpan<KeyBlock *>(data, keys.size()).copy_from(keys);
    return data;
  }
};

class ShapeKeyDropTarget : public ui::TreeViewItemDropTarget {
 private:
  Object &object_;
  Key &key_;
  KeyBlock *drop_kb_;
  KeyFolder *folder_;

  bool changes_folder(const wmDrag &drag) const
  {
    if (!drop_kb_) {
      return true;
    }
    for (auto **kb = static_cast<KeyBlock **>(drag.poin); *kb; kb++) {
      if ((*kb)->folder_id != drop_kb_->folder_id) {
        return true;
      }
    }
    return false;
  }

 public:
  ShapeKeyDropTarget(ui::AbstractTreeViewItem &item,
                     Object &object,
                     Key &key,
                     KeyBlock *drop_kb,
                     KeyFolder *folder)
      : TreeViewItemDropTarget(item,
                               drop_kb ? ui::DropBehavior::Reorder : ui::DropBehavior::Insert),
        object_(object),
        key_(key),
        drop_kb_(drop_kb),
        folder_(folder)
  {
  }

  bool can_drop(const wmDrag &drag, const char ** /*r_disabled_hint*/) const override
  {
    if (drag.type != WM_DRAG_SHAPE_KEY || !ID_IS_EDITABLE(&object_) ||
        ID_IS_OVERRIDE_LIBRARY(&object_) || !ID_IS_EDITABLE(object_.data) ||
        ID_IS_OVERRIDE_LIBRARY(object_.data))
    {
      return false;
    }

    const KeyBlock **drag_shapekey = static_cast<const KeyBlock **>(drag.poin);
    return drag_shapekey && drag_shapekey[0] && BLI_findindex(&key_.block, drag_shapekey[0]) >= 0;
  }

  std::string drop_tooltip(const ui::DragInfo &drag_info) const override
  {
    const StringRef drag_name = TIP_("Selected Keys");
    if (changes_folder(drag_info.drag_data)) {
      return folder_ ? fmt::format(fmt::runtime(TIP_("Move selected keys to {}")), folder_->name) :
                       TIP_("Move selected keys to the top level");
    }
    const StringRef drop_name = drop_kb_->name;

    switch (drag_info.drop_location) {
      case ui::DropLocation::Into:
        BLI_assert_unreachable();
        break;
      case ui::DropLocation::Before:
        if (drop_kb_ == key_.block.first()) {
          return TIP_("Cannot move above basis shape key");
        }
        return fmt::format(fmt::runtime(TIP_("Move {} above {}")), drag_name, drop_name);
      case ui::DropLocation::After:
        return fmt::format(fmt::runtime(TIP_("Move {} below {}")), drag_name, drop_name);
      default:
        BLI_assert_unreachable();
        break;
    }

    return "";
  }

  bool on_drop(bContext *C, const ui::DragInfo &drag_info) const override
  {
    KeyBlock **drag_shapekey = static_cast<KeyBlock **>(drag_info.drag_data.poin);
    if (changes_folder(drag_info.drag_data)) {
      const int folder_id = folder_ ? folder_->identifier : 0;
      for (KeyBlock **kb = drag_shapekey; *kb; kb++) {
        (*kb)->folder_id = folder_id;
      }
      DEG_id_tag_update(&key_.id, ID_RECALC_SYNC_TO_EVAL);
      WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, &object_);
      ED_undo_push(C, "Move Shape Keys to Folder");
      return true;
    }

    const int first_drag_index = BLI_findindex(&key_.block, drag_shapekey[0]);
    int drop_index = BLI_findindex(&key_.block, drop_kb_);
    switch (drag_info.drop_location) {
      case ui::DropLocation::Into:
        BLI_assert_unreachable();
        break;
      case ui::DropLocation::Before:
        if (drop_index == 0) {
          return false;
        }
        drop_index -= int(first_drag_index < drop_index);
        break;
      case ui::DropLocation::After:
        drop_index += int(first_drag_index > drop_index);
        break;
    }

    for (int i = 0; drag_shapekey[i] != nullptr; i++) {
      const int drag_index = BLI_findindex(&key_.block, drag_shapekey[i]);
      if (drag_index == -1) {
        continue;
      }
      if (i > 0) {
        /* Place subsequent items directly after the previously moved item. */
        drop_index += int(drag_index > drop_index);
      }
      BKE_keyblock_move(&object_, drag_index, drop_index);
    }

    DEG_id_tag_update(object_.data, ID_RECALC_GEOMETRY);
    WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, &object_);
    ED_undo_push(C, "Drop Active Shape Key");

    return true;
  }
};

class ShapeKeyItem : public ui::AbstractTreeViewItem {
 private:
  ShapeKey shape_key_;
  KeyFolder *folder_;

 public:
  ShapeKeyItem(Object *object, Key *key, KeyBlock *kb, int index, KeyFolder *folder)
      : folder_(folder)
  {
    label_ = kb->name;
    shape_key_.object = object;
    shape_key_.key = key;
    shape_key_.kb = kb;
    shape_key_.index = index;
  };

  void build_row(ui::Layout &row) override
  {
    uiItemL_ex(&row, this->label_, ICON_SHAPEKEY_DATA, false, false);
    ui::Layout &sub = row.row(true);
    sub.alignment_set(ui::LayoutAlign::Right);
    sub.use_property_decorate_set(false);
    PointerRNA shapekey_ptr = RNA_pointer_create_discrete(
        &shape_key_.key->id, RNA_ShapeKey, shape_key_.kb);

    if (shape_key_.key->type == KEY_NORMAL) {
      sub.prop(&shapekey_ptr, "frame", ui::ITEM_R_ICON_ONLY, std::nullopt, ICON_NONE);
    }
    else {
      if (shape_key_.index > 0) {
        sub.prop(&shapekey_ptr, "value", ui::ITEM_R_ICON_ONLY, std::nullopt, ICON_NONE);
      }
    }

    sub.prop(&shapekey_ptr, "mute", ui::ITEM_R_ICON_ONLY, std::nullopt, ICON_NONE);
    sub.prop(&shapekey_ptr, "lock_shape", ui::ITEM_R_ICON_ONLY, std::nullopt, ICON_NONE);
    if (shape_key_.kb->flag & KEYBLOCK_MUTE) {
      row.active_set(false);
    }
  }

  std::optional<bool> should_be_active() const override
  {
    /* Activating a tree item opens its parents. Keep the active key editable when hidden. */
    return shape_key_.object->shapenr == shape_key_.index + 1 &&
           !(parent_ && parent_->is_collapsed());
  }

  bool matches_single(const AbstractTreeViewItem &other) const override
  {
    const auto *item = dynamic_cast<const ShapeKeyItem *>(&other);
    return item && shape_key_.kb == item->shape_key_.kb;
  }

  void on_activate(bContext &C) override
  {
    PointerRNA object_ptr = RNA_pointer_create_discrete(
        &shape_key_.object->id, RNA_Object, shape_key_.object);
    PropertyRNA *prop = RNA_struct_find_property(&object_ptr, "active_shape_key_index");
    RNA_property_int_set(&object_ptr, prop, shape_key_.index);
    RNA_property_update(&C, &object_ptr, prop);

    ED_undo_push(&C, "Set Active Shape Key");
  }

  std::optional<bool> should_be_selected() const override
  {
    return shape_key_.kb->flag & KEYBLOCK_SEL;
  }

  void set_selected(const bool select) override
  {
    /* Range selection walks the whole tree, including children hidden by a folder. */
    if (select && parent_ && parent_->is_collapsed()) {
      return;
    }
    AbstractViewItem::set_selected(select);
    SET_FLAG_FROM_TEST(shape_key_.kb->flag, select, KEYBLOCK_SEL);
  }

  bool supports_renaming() const override
  {
    return true;
  }

  bool rename(const bContext &C, StringRefNull new_name) override
  {
    PointerRNA shapekey_ptr = RNA_pointer_create_discrete(
        &shape_key_.key->id, RNA_ShapeKey, shape_key_.kb);
    PropertyRNA *prop = RNA_struct_find_property(&shapekey_ptr, "name");
    RNA_property_string_set(&shapekey_ptr, prop, new_name.c_str());
    RNA_property_update(&const_cast<bContext &>(C), &shapekey_ptr, prop);
    ED_undo_push(const_cast<bContext *>(&C), "Rename shape key");
    return true;
  }

  StringRef get_rename_string() const override
  {
    return label_;
  }

  void delete_item(bContext *C) override
  {
    Main *bmain = CTX_data_main(C);
    BKE_object_shapekey_remove(bmain, shape_key_.object, shape_key_.kb);
    DEG_id_tag_update(&shape_key_.object->id, ID_RECALC_GEOMETRY);
    DEG_relations_tag_update(CTX_data_main(C));
    WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, nullptr);
    ED_undo_grouped_push(C, "Delete Shape Key");
  }

  void build_context_menu(bContext &C, ui::Layout &layout) const override
  {
    MenuType *mt = WM_menutype_find("MESH_MT_shape_key_tree_context_menu", true);
    if (!mt) {
      return;
    }
    ui::menutype_draw(&C, mt, &layout);
  }

  std::unique_ptr<ui::AbstractViewItemDragController> create_drag_controller() const override
  {
    if (shape_key_.index == 0) {
      return nullptr;
    }
    return std::make_unique<ShapeKeyDragController>(
        static_cast<ShapeKeyTreeView &>(get_tree_view()), shape_key_);
  }

  std::unique_ptr<ui::TreeViewItemDropTarget> create_drop_target() override
  {
    return std::make_unique<ShapeKeyDropTarget>(
        *this, *shape_key_.object, *shape_key_.key, shape_key_.kb, folder_);
  }
};

class ShapeKeyFolderItem : public ui::AbstractTreeViewItem {
 private:
  Object &object_;
  Key &key_;
  KeyFolder &folder_;

 public:
  ShapeKeyFolderItem(Object &object, Key &key, KeyFolder &folder)
      : object_(object), key_(key), folder_(folder)
  {
    label_ = folder.name;
    disable_activatable();
    is_flat_ = true;
  }

  void add_key(KeyBlock &kb, const int index)
  {
    add_tree_item<ShapeKeyItem>(&object_, &key_, &kb, index, &folder_);
  }

  bool matches_single(const AbstractTreeViewItem &other) const override
  {
    const auto *item = dynamic_cast<const ShapeKeyFolderItem *>(&other);
    return item && &folder_ == &item->folder_;
  }

  bool all_keys_muted() const
  {
    for (const KeyBlock &kb : key_.block) {
      if (kb.folder_id == folder_.identifier && !(kb.flag & KEYBLOCK_MUTE)) {
        return false;
      }
    }
    return true;
  }

  void build_row(ui::Layout &row) override
  {
    PointerRNA ptr = RNA_pointer_create_discrete(&key_.id, RNA_ShapeKeyFolder, &folder_);
    row.prop(&ptr, "name", ui::ITEM_R_NO_BG, "", ICON_FILE_FOLDER);
    ui::Layout &controls = row.row(true);
    controls.alignment_set(ui::LayoutAlign::Right);
    controls.label(fmt::format("({})", children_.size()), ICON_NONE);
    controls.prop(&ptr, "mute", ui::ITEM_R_ICON_ONLY, std::nullopt, ICON_NONE);
    if (!children_.is_empty() && all_keys_muted()) {
      row.active_set(false);
    }
    PointerRNA props = controls.op("OBJECT_OT_shape_key_folder_remove", "", ICON_X);
    RNA_int_set(&props, "folder_id", folder_.identifier);
  }

  std::optional<bool> should_be_collapsed() const override
  {
    if (!ID_IS_EDITABLE(&key_) || ID_IS_OVERRIDE_LIBRARY(&key_)) {
      return std::nullopt;
    }
    return folder_.is_collapsed;
  }

  void on_collapse_change(bContext &C, const bool is_collapsed) override
  {
    if (!ID_IS_EDITABLE(&key_) || ID_IS_OVERRIDE_LIBRARY(&key_)) {
      return;
    }
    /* Searching can temporarily expand parents. Only store the user's disclosure choice. */
    folder_.is_collapsed = is_collapsed;
    DEG_id_tag_update(&key_.id, ID_RECALC_SYNC_TO_EVAL);
    WM_event_add_notifier(&C, NC_OBJECT | ND_DRAW, &object_);
    ED_undo_push(&C, "Toggle Shape Key Folder");
  }

  std::unique_ptr<ui::TreeViewItemDropTarget> create_drop_target() override
  {
    return std::make_unique<ShapeKeyDropTarget>(*this, object_, key_, nullptr, &folder_);
  }
};

void ShapeKeyTreeView::build_tree()
{
  Key *key = BKE_key_from_object(&object_);
  if (key == nullptr) {
    return;
  }

  is_flat_ = key->folders.is_empty();
  /* Keep the reference key at the top, then folders, then the remaining ungrouped keys. */
  if (KeyBlock *basis = static_cast<KeyBlock *>(key->block.first())) {
    add_tree_item<ShapeKeyItem>(&object_, key, basis, 0, nullptr);
  }
  Map<int, ShapeKeyFolderItem *> folders;
  for (KeyFolder &folder : key->folders) {
    ShapeKeyFolderItem &item = add_tree_item<ShapeKeyFolderItem>(object_, *key, folder);
    if (!folder.is_collapsed) {
      item.uncollapse_by_default();
    }
    folders.add(folder.identifier, &item);
  }
  for (const auto [index, kb] : key->block.enumerate()) {
    if (index == 0) {
      continue;
    }
    if (ShapeKeyFolderItem *parent = folders.lookup_default(kb.folder_id, nullptr)) {
      parent->add_key(kb, index);
    }
    else {
      add_tree_item<ShapeKeyItem>(&object_, key, &kb, index, nullptr);
    }
  }
}

void template_tree(ui::Layout *layout, bContext *C)
{
  Object *ob = ed::object::context_active_object(C);
  if (ob == nullptr) {
    return;
  }

  ui::Block *block = layout->block();

  ui::AbstractTreeView *tree_view = block_add_view(
      *block,
      "Shape Key Tree View",
      std::make_unique<ed::object::shapekey::ShapeKeyTreeView>(*ob));
  tree_view->set_context_menu_title("Shape Key");
  tree_view->set_default_rows(4);
  tree_view->allow_multiselect_items();

  ui::TreeViewBuilder::build_tree_view(*C, *tree_view, *layout);
}
}  // namespace blender::ed::object::shapekey
