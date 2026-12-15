# SPDX-License-Identifier: GPL-2.0-or-later
"""Optional foreground compute path for seeded bristle marks."""

SOURCE = """
void main()
{
  ivec2 p = ivec2(gl_GlobalInvocationID.xy);
  if (any(greaterThanEqual(p, textureSize(paintSource, 0)))) {
    return;
  }
  vec4 original = texelFetch(paintSource, p, 0);
  vec3 pigment = original.rgb;
  float best = 0.0;
  ivec2 last = textureSize(stampData, 0) - ivec2(1);
  for (int j = -1; j <= 1; ++j) {
    for (int i = -1; i <= 1; ++i) {
      ivec2 cell = clamp(p / stampSize + ivec2(i, j), ivec2(0), last);
      vec4 stamp = texelFetch(stampData, cell, 0);
      vec4 color = texelFetch(stampColor, cell, 0);
      vec2 uv = (vec2(p) - stamp.xy) / float(stampSize);
      float a = dot(uv, stamp.zw);
      float b = dot(uv, vec2(-stamp.w, stamp.z));
      float strength = 1.0 - 0.55*a*a - 3.5*b*b + 0.09*cos(44.0*b + color.a*30.0);
      if (strength > best && texelFetch(paintSource, ivec2(stamp.xy), 0).a > 0.0) {
        best = strength;
        pigment = color.rgb;
      }
    }
  }
  float factor = original.a > 0.0 ? clamp(best*4.0, 0.0, 1.0) : 0.0;
  imageStore(paintResult, p, vec4(mix(original.rgb, pigment, factor), original.a));
}
"""


def render_marks(rgb, alpha, cx, cy, cos, sin, pigment, tint, size):
    import gpu
    import numpy as np
    h, w = rgb.shape[:2]

    def texture(array):
        data = np.ascontiguousarray(array, dtype=np.float32)
        buffer = gpu.types.Buffer('FLOAT', data.size, data.ravel())
        return gpu.types.GPUTexture((data.shape[1], data.shape[0]), format='RGBA32F', data=buffer)

    info = gpu.types.GPUShaderCreateInfo()
    info.image(0, 'RGBA32F', 'FLOAT_2D', 'paintResult', qualifiers={'WRITE'})
    info.push_constant('INT', 'stampSize')
    names = ('paintSource', 'stampData', 'stampColor')
    for slot, name in enumerate(names):
        info.sampler(slot, 'FLOAT_2D', name)
    info.local_group_size(8, 8)
    info.compute_source(SOURCE)
    shader = gpu.shader.create_from_info(info)
    sources = (texture(np.concatenate((rgb, alpha), axis=2)),
               texture(np.stack((cx, cy, cos, sin), axis=2)),
               texture(np.concatenate((pigment, tint[:, :, None]), axis=2)))
    output = gpu.types.GPUTexture((w, h), format='RGBA32F')
    for name, image in zip(names, sources):
        shader.uniform_sampler(name, image)
    shader.uniform_int('stampSize', size)
    shader.image('paintResult', output)
    gpu.compute.dispatch(shader, (w+7)//8, (h+7)//8, 1)
    result = np.asarray(output.read()).reshape(h, w, 4)[:, :, :3].copy()
    if not np.isfinite(result).all():
        raise ValueError("Invalid compute result")
    return result
