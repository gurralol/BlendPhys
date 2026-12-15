/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "testing/testing.h"

#include "IMB_paint_deposition.hh"

namespace blender::imbuf::tests {

TEST(PaintDeposition, FlowAndOpacity)
{
  const PaintDeposition dab{0.25f, 0.8f, true, true, 0.0f, 0.0f, 0};
  EXPECT_FLOAT_EQ(dab.coverage(0, 0.5f), 65535.0f * 0.1f);
  EXPECT_FLOAT_EQ(dab.coverage(0, 1.0f), 13107.0f);
  EXPECT_FLOAT_EQ(dab.coverage(13107, 1.0f), 22937.25f);
  EXPECT_FLOAT_EQ(dab.coverage(13107, 0.0f), 13107.0f);
}

TEST(PaintDeposition, NoBuildUp)
{
  const PaintDeposition dab{0.25f, 0.8f, false, true, 0.0f, 0.0f, 0};
  EXPECT_FLOAT_EQ(dab.coverage(13107, 1.0f), 13107.0f);
  EXPECT_FLOAT_EQ(dab.coverage(13107, 0.5f), 13107.0f);
}

TEST(PaintDeposition, FallingPressurePreservesCoverage)
{
  const PaintDeposition dab{1.0f, 0.1f, true, true, 0.0f, 0.0f, 0};
  EXPECT_FLOAT_EQ(dab.coverage(32768, 1.0f), 32768.0f);
}

}  // namespace blender::imbuf::tests
