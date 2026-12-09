# gpu-alloc 0.6.2, patched for evoview

This directory is the published `gpu-alloc` 0.6.2 crate (crates.io, MIT OR Apache-2.0, by Zakarum; the published
crate carries no licence files - the texts are in its repository, https://github.com/zakarumych/gpu-alloc) with ONE
change, in `src/allocator.rs`, marked `evoview:` in the source. The change alone is `evoview-free-list.diff` beside
this file. `Cargo.toml` wires the copy in:

```toml
[patch.crates-io]
gpu-alloc = { path = "vendor/gpu-alloc" }
```

wgpu-hal 22's Vulkan backend allocates all device memory through this crate (the version wgpu-hal 22.0.0 asks for).

## What changed

`GpuAllocator::alloc_internal` picks a strategy per request. Upstream:

| request | strategy |
|---|---|
| at or over the dedicated threshold | a `VkDeviceMemory` of its own |
| transient (wgpu's staging buffers) | the free-list allocator |
| everything else: every texture, every vertex / index / uniform buffer | the **buddy** allocator |

The buddy allocator only hands out powers of two. A texture with a full mip chain is 4/3 of a power of two, so it
got a block of twice its top level: a 2048 x 2048 BC7 map (5.33 MB) took 8 MB, a 4096 x 4096 one (21.3 MB) took
32 MB, a 2560 x 1440 RGBA16F render target (28.1 MB) took 32 MB. Measured on Imola with a GT3 at 2560 x 1440: wgpu
had created 2,724 MB of textures and buffers and the process held 3,792 MB of dedicated VRAM.

The patch sends "everything else" to the free-list allocator as well, which gives each request its own size (to
the alignment asked for) out of the same kind of block, merges neighbouring free ranges and returns a block to the
driver when nothing is left in it. Same scene: 2,814 MB with `MemoryHints::MemoryUsage` (render.rs
`memory_hints`), 3,123 MB with wgpu's default hints. The picture is the same to the bit; frame time is unchanged
(the allocator runs when a resource is created, not when it is drawn).

`EVOVIEW_GPU_BUDDY=1` keeps upstream's choice (for A/B runs).

## Why it is safe

- The free-list allocator is upstream's own, already used for every staging buffer; it is a general allocator
  (first fit, searched from the newest block; neighbouring free ranges merge), not a ring or a bump allocator,
  so it does not depend on its blocks being short-lived.
- A block remembers which allocator it came from (`MemoryBlockFlavor`), so freeing goes back to the right one
  whatever the switch says.
- The size limits hold: a request reaches this branch only below `dedicated_threshold.min(heap / 32)`, and the
  free list's largest block is never smaller than that (`final_free_list_chunk` is raised to at least the
  transient threshold, itself at least the dedicated one, and capped by the same `heap / 32`).
- Host-visible blocks stay mapped for their lifetime, as upstream's free-list blocks are. Long-lived host-visible
  buffers (read-back buffers) now share blocks with staging buffers, so such a block is returned to the driver
  only when both kinds have left it; measured, the host-visible memory held at steady state went DOWN with
  `MemoryUsage` hints (64 MB blocks instead of up to 512 MB ones) and the process commit with it.
- More, smaller `VkDeviceMemory` objects: Imola + a GT3 is 23 blocks and 57 dedicated allocations, against a
  limit of 4,096 (`maxMemoryAllocationCount`); the count grows with the scene's size in units of 64 MB.

## When to drop it

When wgpu stops allocating through gpu-alloc (wgpu's own plan, gfx-rs/wgpu#5925, is to move the Vulkan backend
to `gpu-allocator`), or when gpu-alloc lets the caller choose the strategy.

## Second change: host-visible memory keeps wgpu's Performance block sizes

`MemoryHints::MemoryUsage` also shrank the blocks for host-visible memory (staging and mapped buffers): 16 MB
transient threshold, 8-64 MB free-list chunks. Together with evoview's 96 MB staging cap that raised the process
working set while driving on Imola from ~0.82 GB to ~1.42 GB. Memory types with `HOST_VISIBLE` now use the
Performance values (128 MB transient threshold, 32 MB dedicated threshold, 128-512 MB chunks); device-local memory
keeps the small blocks and the VRAM saving. Imola: 2.50 GB VRAM, 0.84 GB working set; pictures identical.
`EVOVIEW_GPU_HOST_SMALL=1` turns it off.
