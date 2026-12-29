# Host tests

## GDMA drawing

Draws whole frames with `GdmaFrameWriter` (`gdma_frame_writer.h`, the path `draw_pixels` takes for a whole frame) and
with the GDMA backend's `draw_pixels` pixel loop of v0.4.0 (`reference_draw.h`, copied verbatim from `gdma_dma.cpp` by
`make_reference.py`), from the same buffers full of pseudo-random control bits, over panel geometries, layouts, scan
wirings, rotations, pixel formats and images: 256 frames. The writer's bytes must be the loop's, all of them. The CI
runs `make check` (`.github/workflows/host-test.yml`).

```sh
make check     # build and run
```

`make_reference.py` writes `reference_draw.h` again: only on the release it stands for (v0.4.0), since
`draw_pixels` now takes the writer's path for a whole frame. `stubs/` stands in for the few ESP-IDF headers the drawing
code includes.

## FM6373 frame format

`fm6373_test.cpp` compares the samples built by `fm6373_frame.h` with the reference code of
[the driving guide](../../docs/fm6373/FM6373_DRIVING_GUIDE.md), then replays the descriptor rings as the DMA reads them,
with buffer flips. It runs twice: with the guide's timing and with the wider row pulse offered in menuconfig.
