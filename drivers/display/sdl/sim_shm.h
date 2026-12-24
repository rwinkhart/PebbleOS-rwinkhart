/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdint.h>

// The native SDL display can publish its frames to POSIX shared memory
// (`-F NAME`) instead of an SDL window. This header is the contract between
// the display bottom half and whoever maps it, such as the Godot
// proof-of-concept in tools/godot-pebble-sim. It depends on nothing but
// <stdint.h>, so the reader can be a host program in another language.
//
// Layout: this header at offset 0, padded to PBL_SIM_SHM_FRAME_OFFSET, then
// frame_bytes bytes of 8-bit XRGB2222 pixels. The writer publishes a frame
// with a seqlock on `sequence`: odd while a frame is being copied, even when
// it is complete, incremented twice per frame. A reader retries while it is
// odd and until two reads of it match.
//
// `magic` is written last, with release ordering, so a reader that sees it
// also sees the geometry.
//
// Linux only: the object lives under /dev/shm.

#define PBL_SIM_SHM_MAGIC        0x50424C53u  // "PBLS"
#define PBL_SIM_SHM_VERSION      1u

#define PBL_SIM_SHM_FORMAT_XRGB2222 1u

// The display bottom half keeps at most this many rows of the round mask (one
// byte per row of the top half); the tallest supported panel needs 130.
#define PBL_SIM_SHM_MAX_MASK     512u

// Where the pixels start. The header is padded to this, leaving room to grow.
#define PBL_SIM_SHM_FRAME_OFFSET 1024u

struct pbl_sim_shm {
  uint32_t magic;
  uint32_t version;
  uint32_t sequence;
  uint32_t width;
  uint32_t height;
  uint32_t format;       // PBL_SIM_SHM_FORMAT_*
  uint32_t frame_bytes;  // bytes of pixels after the header; == width * height
  uint32_t mask_rows;    // rows of `mask` set, 0 for a rectangular display
  uint8_t mask[PBL_SIM_SHM_MAX_MASK];
  uint8_t pad[PBL_SIM_SHM_FRAME_OFFSET - (8u * 4u + PBL_SIM_SHM_MAX_MASK)];
};

#ifdef __cplusplus
static_assert(sizeof(struct pbl_sim_shm) == PBL_SIM_SHM_FRAME_OFFSET,
              "pbl_sim_shm must end where the frame starts");
#else
_Static_assert(sizeof(struct pbl_sim_shm) == PBL_SIM_SHM_FRAME_OFFSET,
               "pbl_sim_shm must end where the frame starts");
#endif
