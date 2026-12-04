/* SPDX-FileCopyrightText: 2026 Core Devices LLC */
/* SPDX-License-Identifier: Apache-2.0 */

#include "bottom.h"

#ifndef __EMSCRIPTEN__
#include <errno.h>

#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <posix_host.h>
#include <pthread.h>
#include <sdl_bottom.h>

#ifndef __EMSCRIPTEN__
#include "sim_shm.h"
#define PBL_SDL_SHM 1
#endif

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#endif

// Frames come from the firmware's display thread; the window is drawn on the
// main thread.

static pthread_mutex_t s_lock = PTHREAD_MUTEX_INITIALIZER;
static uint8_t *s_raw;
static uint32_t *s_fb;
static int s_width;
static int s_height;
static uint8_t *s_mask;
static bool s_dirty;
static bool s_sunlight;

static int s_scale = 1;
static const char *s_screenshot_path;

// Set by -F: frames go to POSIX shared memory instead of the SDL window.
#ifdef PBL_SDL_SHM
static char s_shm_name[256];
static struct pbl_sim_shm *s_shm;
static size_t s_shm_size;
#endif

static SDL_Window *s_window;
static SDL_Renderer *s_renderer;
static SDL_Texture *s_texture;

// The panel's 64 colors as seen on a watch in sunlight, RGB888 indexed by
// the pixel's RGB222 (the developer guides' color picker "Sunlight" palette).
static const uint32_t s_sunlight_lut[64] = {
  0x000000, 0x001e41, 0x004387, 0x0068ca, 0x2b4a2c, 0x27514f, 0x16638d, 0x007dce,
  0x5e9860, 0x5c9b72, 0x57a5a2, 0x4cb4db, 0x8ee391, 0x8ee69e, 0x8aebc0, 0x84f5f1,
  0x4a161b, 0x482748, 0x40488a, 0x2f6bcc, 0x564e36, 0x545454, 0x4f6790, 0x4180d0,
  0x759a64, 0x759d76, 0x71a6a4, 0x69b5dd, 0x9ee594, 0x9de7a0, 0x9becc2, 0x95f6f2,
  0x99353f, 0x983e5a, 0x955694, 0x8f74d2, 0x9d5b4d, 0x9d6064, 0x9a7099, 0x9587d5,
  0xafa072, 0xaea382, 0xababab, 0xa7bae2, 0xc9e89d, 0xc9eaa7, 0xc7f0c8, 0xc3f9f7,
  0xe35462, 0xe25874, 0xe16aa3, 0xde83dc, 0xe66e6b, 0xe6727c, 0xe37fa7, 0xe194df,
  0xf1aa86, 0xf1ad93, 0xefb5b8, 0xecc3eb, 0xffeeab, 0xfff1b5, 0xfff6d3, 0xffffff,
};

static uint32_t prv_xrgb2222_to_argb8888(uint8_t c) {
  if (s_sunlight) {
    return 0xff000000u | s_sunlight_lut[c & 0x3f];
  }
  uint32_t r = ((c >> 4) & 0x3) * 0x55;
  uint32_t g = ((c >> 2) & 0x3) * 0x55;
  uint32_t b = (c & 0x3) * 0x55;
  return 0xff000000u | (r << 16) | (g << 8) | b;
}

static bool prv_masked(int x, int y) {
  if (s_mask == nullptr) {
    return false;
  }
  int qx = (x < s_width / 2) ? x : (s_width - 1 - x);
  int qy = (y < s_height / 2) ? y : (s_height - 1 - y);
  return qx < s_mask[qy];
}

// With s_lock held.
#ifdef PBL_SDL_SHM
static void prv_shm_close(void) {
  if (s_shm != nullptr) {
    munmap(s_shm, s_shm_size);
    s_shm = nullptr;
  }
  s_shm_size = 0;
}

// With s_lock held, before the first frame.
static void prv_shm_open(int width, int height, const uint8_t *mask) {
  prv_shm_close();

  const size_t bytes = (size_t)width * (size_t)height;
  const size_t size = PBL_SIM_SHM_FRAME_OFFSET + bytes;
  const int fd = shm_open(s_shm_name, O_CREAT | O_RDWR, 0600);
  if (fd < 0) {
    fprintf(stderr, "shm_open(%s): %s\n", s_shm_name, strerror(errno));
    return;
  }
  if (ftruncate(fd, (off_t)size) != 0) {
    fprintf(stderr, "ftruncate(%s): %s\n", s_shm_name, strerror(errno));
    close(fd);
    return;
  }
  void *p = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  if (p == MAP_FAILED) {
    fprintf(stderr, "mmap(%s): %s\n", s_shm_name, strerror(errno));
    close(fd);
    return;
  }

  close(fd);
  s_shm = p;
  s_shm_size = size;

  struct pbl_sim_shm *shm = s_shm;
  memset(shm, 0, sizeof(*shm));
  shm->version = PBL_SIM_SHM_VERSION;
  shm->width = (uint32_t)width;
  shm->height = (uint32_t)height;
  shm->format = PBL_SIM_SHM_FORMAT_XRGB2222;
  shm->frame_bytes = (uint32_t)bytes;

  int rows = height / 2;
  if (mask != nullptr && rows > 0) {
    if (rows > (int)PBL_SIM_SHM_MAX_MASK) {
      rows = (int)PBL_SIM_SHM_MAX_MASK;
    }
    shm->mask_rows = (uint32_t)rows;
    memcpy(shm->mask, mask, (size_t)rows);
  }

  // Last, so a reader that sees the magic also sees the geometry.
  __atomic_store_n(&shm->magic, PBL_SIM_SHM_MAGIC, __ATOMIC_RELEASE);
}

// With s_lock held. Any thread: the reader pairs this with a seqlock.
static void prv_shm_publish(const uint8_t *fb) {
  struct pbl_sim_shm *shm = s_shm;
  if (shm == nullptr || shm->frame_bytes == 0) {
    return;
  }

  const uint32_t seq = __atomic_load_n(&shm->sequence, __ATOMIC_RELAXED);
  __atomic_store_n(&shm->sequence, seq + 1, __ATOMIC_RELAXED);
  __atomic_thread_fence(__ATOMIC_SEQ_CST);
  memcpy((uint8_t *)shm + PBL_SIM_SHM_FRAME_OFFSET, fb, shm->frame_bytes);
  __atomic_store_n(&shm->sequence, seq + 2, __ATOMIC_RELEASE);
}
#endif // PBL_SDL_SHM

// With s_lock held.
static void prv_convert(void) {
  for (int y = 0; y < s_height; y++) {
    for (int x = 0; x < s_width; x++) {
      int i = y * s_width + x;
      s_fb[i] = prv_masked(x, y) ? 0xff000000u : prv_xrgb2222_to_argb8888(s_raw[i]);
    }
  }
  s_dirty = true;
}

void pbl_display_sdl__bottom_set_geometry(int width, int height, const uint8_t *mask) {
  pthread_mutex_lock(&s_lock);
  s_width = width;
  s_height = height;
  s_raw = realloc(s_raw, width * height);
  s_fb = realloc(s_fb, sizeof(uint32_t) * width * height);
  memset(s_raw, 0, width * height);
  free(s_mask);
  s_mask = nullptr;
  if (mask != nullptr) {
    s_mask = malloc(height / 2);
    memcpy(s_mask, mask, height / 2);
  }
#ifdef PBL_SDL_SHM
  if (s_shm_name[0] != '\0') {
    prv_shm_open(width, height, mask);
  } else {
    prv_convert();
  }
#else
  prv_convert();
#endif
  pthread_mutex_unlock(&s_lock);
}

void pbl_display_sdl__bottom_update(const uint8_t *fb) {
  pthread_mutex_lock(&s_lock);
#ifdef PBL_SDL_SHM
  if (s_shm_name[0] != '\0') {
    prv_shm_publish(fb);
  } else {
    memcpy(s_raw, fb, s_width * s_height);
    prv_convert();
  }
#else
  memcpy(s_raw, fb, s_width * s_height);
  prv_convert();
#endif
  pthread_mutex_unlock(&s_lock);
  posix_host_wake();
}

// Main thread.
#ifdef __EMSCRIPTEN__
EMSCRIPTEN_KEEPALIVE
#endif
void pbl_display_sdl__bottom_set_sunlight(bool sunlight) {
  pthread_mutex_lock(&s_lock);
  s_sunlight = sunlight;
  if (s_fb != nullptr) {
    prv_convert();
  }
  pthread_mutex_unlock(&s_lock);
}

#ifdef __EMSCRIPTEN__
EMSCRIPTEN_KEEPALIVE
#endif
bool pbl_display_sdl__bottom_sunlight(void) {
  return s_sunlight;
}

static void prv_poll(void) {
#ifdef PBL_SDL_SHM
  if (s_shm_name[0] != '\0') {
    return;
  }
#endif
  pthread_mutex_lock(&s_lock);
  if (!s_dirty) {
    pthread_mutex_unlock(&s_lock);
    return;
  }
  if (s_window == nullptr) {
    s_window = SDL_CreateWindow("PebbleOS", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                s_width * s_scale, s_height * s_scale, 0);
    SDL_RaiseWindow(s_window);
    s_renderer = SDL_CreateRenderer(s_window, -1, 0);
    // Input events then come in display coordinates, whatever the scale.
    SDL_RenderSetLogicalSize(s_renderer, s_width, s_height);
    s_texture = SDL_CreateTexture(s_renderer, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STREAMING,
                                  s_width, s_height);
  }
  SDL_UpdateTexture(s_texture, nullptr, s_fb, s_width * (int)sizeof(uint32_t));
  s_dirty = false;
  pthread_mutex_unlock(&s_lock);

  SDL_RenderClear(s_renderer);
  SDL_RenderCopy(s_renderer, s_texture, nullptr, nullptr);
  SDL_RenderPresent(s_renderer);
}

static void prv_exit(void) {
#ifdef PBL_SDL_SHM
  if (s_shm_name[0] != '\0') {
    pthread_mutex_lock(&s_lock);
    prv_shm_close();
    pthread_mutex_unlock(&s_lock);
    shm_unlink(s_shm_name);
    return;
  }
#endif
  if (s_screenshot_path == nullptr) {
    return;
  }
  pthread_mutex_lock(&s_lock);
  if (s_fb != nullptr) {
    SDL_Surface *surface = SDL_CreateRGBSurfaceWithFormatFrom(
        s_fb, s_width, s_height, 32, s_width * (int)sizeof(uint32_t), SDL_PIXELFORMAT_ARGB8888);
    if (SDL_SaveBMP(surface, s_screenshot_path) != 0) {
      fprintf(stderr, "cannot save %s: %s\n", s_screenshot_path, SDL_GetError());
    }
    SDL_FreeSurface(surface);
  }
  pthread_mutex_unlock(&s_lock);
}

POSIX_HOST_HOOK(.poll = prv_poll, .exit = prv_exit)

static void prv_handle_event(const SDL_Event *event) {
  if (event->type == SDL_KEYDOWN && !event->key.repeat && event->key.keysym.sym == SDLK_l &&
      !(event->key.keysym.mod & (KMOD_CTRL | KMOD_GUI | KMOD_ALT))) {
    pbl_display_sdl__bottom_set_sunlight(!s_sunlight);
  }
}

SDL_EVENT_HANDLER(prv_handle_event)

static void prv_set_scale(const char *value) {
  s_scale = atoi(value);
}

static void prv_set_screenshot(const char *value) {
  s_screenshot_path = value;
}

static void prv_set_sunlight(const char *value) {
  s_sunlight = true;
}

#ifdef PBL_SDL_SHM
static void prv_set_shm(const char *value) {
  snprintf(s_shm_name, sizeof(s_shm_name), "%s%s", value[0] == '/' ? "" : "/", value);
  // Headless: SDL starts on its dummy video driver, unless one was chosen.
  setenv("SDL_VIDEODRIVER", "dummy", 0);
}
#endif

POSIX_HOST_OPTION(.flag = 's', .arg = "scale", .help = "window scale factor", .set = prv_set_scale)
POSIX_HOST_OPTION(.flag = 'S', .arg = "out.bmp", .help = "save the last frame here when quitting",
                  .set = prv_set_screenshot)
POSIX_HOST_OPTION(.flag = 'l', .help = "show the colors as in sunlight (toggle with L)",
                  .set = prv_set_sunlight)
#ifdef PBL_SDL_SHM
POSIX_HOST_OPTION(.flag = 'F', .arg = "NAME",
                  .help = "publish frames to POSIX shared memory NAME instead of a window",
                  .set = prv_set_shm)
#endif
